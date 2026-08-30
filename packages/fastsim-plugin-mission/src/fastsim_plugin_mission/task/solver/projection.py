"""Pure physical-to-planning robot state projection.

The projection owns reference-link rebasing and its inverse.  Solver adapters
receive only the ordinary root and joint values in ``ProjectedPlanningState``;
all physical provenance and periodic-coordinate state stays in the separate,
request-local ``ProjectionContext``.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from enum import StrEnum
from hashlib import sha256
from typing import TypeAlias, TypeGuard

from fastsim_plugin_mission.task.ports.kinematics import (
    PhysicalJointKind,
    PhysicalJointModel,
    PhysicalJointPositionReporting,
    PhysicalJointRange,
    PhysicalJointState,
    PhysicalModelToken,
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    PhysicalRobotState,
    validate_physical_robot_model,
    validate_physical_robot_state,
)
from fastsim_plugin_mission.task.ports.models import StateRevision
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.core.models import Pose, Transform


class CarrierMode(StrEnum):
    """Whether carrier coordinates are held or planned by the solver."""

    FROZEN = "frozen"
    PLANNED = "planned"


class ProjectionKind(StrEnum):
    """Kinematic projection selected from the physical reference-link path."""

    IDENTITY = "identity"
    PLANAR_SE2 = "planar_se2"


class ProjectionErrorCode(StrEnum):
    INVALID_DEFINITION = "invalid_definition"
    INVALID_MODEL = "invalid_model"
    REFERENCE_LINK_NOT_FOUND = "reference_link_not_found"
    REFERENCE_PATH_INVALID = "reference_path_invalid"
    UNSUPPORTED_CARRIER_TOPOLOGY = "unsupported_carrier_topology"
    INVALID_SOLVER_LAYOUT = "invalid_solver_layout"
    SPEC_MISMATCH = "spec_mismatch"
    SNAPSHOT_INVALID = "snapshot_invalid"
    ROBOT_NOT_FOUND = "robot_not_found"
    MODEL_MISMATCH = "model_mismatch"
    REVISION_MISMATCH = "revision_mismatch"
    JOINT_LAYOUT_MISMATCH = "joint_layout_mismatch"
    REFERENCE_POSE_MISSING = "reference_pose_missing"
    INVALID_CAPABILITIES = "invalid_capabilities"
    PLANNED_EXECUTION_UNSUPPORTED = "planned_execution_unsupported"
    PERIODIC_LIFT_REQUIRED = "periodic_lift_required"
    PERIODIC_LIFT_MISMATCH = "periodic_lift_mismatch"
    CARRIER_NOT_SETTLED = "carrier_not_settled"
    REQUEST_MISMATCH = "request_mismatch"
    INPUT_DIGEST_MISMATCH = "input_digest_mismatch"
    CONTEXT_DIGEST_MISMATCH = "context_digest_mismatch"
    TRAJECTORY_INVALID = "trajectory_invalid"
    TRAJECTORY_DISCONTINUITY = "trajectory_discontinuity"
    FROZEN_CARRIER_MOVED = "frozen_carrier_moved"
    IMPLICIT_FULL_TURN = "implicit_full_turn"
    TRAJECTORY_LIMIT_EXCEEDED = "trajectory_limit_exceeded"


@dataclass(frozen=True, slots=True)
class ProjectionError:
    code: ProjectionErrorCode
    message: str
    operation: str
    retryable: bool = False
    request_id: str | None = None
    robot_instance_id: str | None = None
    expected_revision: StateRevision | None = None
    actual_revision: StateRevision | None = None
    expected_digest: str | None = None
    actual_digest: str | None = None


@dataclass(frozen=True, slots=True)
class ProjectionDefinition:
    """Minimal planning semantics for one physical robot model."""

    reference_link: str
    carrier_mode: CarrierMode = CarrierMode.FROZEN


@dataclass(frozen=True, slots=True)
class ProjectionCapabilities:
    """Execution capabilities established outside the projection core."""

    carrier_prefix_preserved: bool = False
    frozen_carrier_hold: bool = False
    planned_carrier_execution: bool = False


@dataclass(frozen=True, slots=True)
class PeriodicJointLift:
    """An unwrapped coordinate tied to one exact physical state basis."""

    joint_id: str
    unwrapped_position: float
    state_revision: StateRevision
    controller_epoch: StateRevision


@dataclass(frozen=True, slots=True)
class PeriodicTurnIntent:
    """Explicit authorization for complete turns of one periodic coordinate."""

    joint_id: str
    turn_count: int


@dataclass(frozen=True, slots=True)
class PlanningJointState:
    """Ordinary solver-neutral joint state in one exact layout."""

    joint_names: tuple[str, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...] | None
    acceleration: tuple[float, ...] | None
    revision: StateRevision


@dataclass(frozen=True, slots=True)
class ProjectedPlanningState:
    """The only robot state that a solver adapter needs to materialize."""

    robot_instance_id: str
    root_world_pose: Pose
    joints: PlanningJointState


@dataclass(frozen=True, slots=True)
class CompiledProjectionSpec:
    definition: ProjectionDefinition
    kind: ProjectionKind
    physical_model: PhysicalRobotModel
    model_token: PhysicalModelToken
    native_root_link: str
    physical_joint_layout: tuple[str, ...]
    solver_joint_layout: tuple[str, ...]
    carrier_joint_path: tuple[str, ...]
    carrier_joint_ids: tuple[str, ...]
    carrier_neutral_positions: tuple[float, ...]
    carrier_axis_signs: tuple[float, ...]
    yaw_joint_id: str | None
    yaw_period: float | None
    solver_root_to_reference_neutral: Transform
    spec_digest: str


@dataclass(frozen=True, slots=True)
class ProjectionContext:
    """Immutable one-request inverse basis retained outside the solver."""

    request_id: str
    robot_instance_id: str
    observation_id: int | str
    generation: int
    world_revision: StateRevision
    simulation_epoch: StateRevision
    timestamp_s: float
    state_revision: StateRevision
    controller_epoch: StateRevision
    model_token: PhysicalModelToken
    spec_digest: str
    physical_joint_layout: tuple[str, ...]
    solver_joint_layout: tuple[str, ...]
    captured_physical_position: tuple[float, ...]
    captured_physical_velocity: tuple[float | None, ...]
    captured_physical_acceleration: tuple[float | None, ...]
    captured_carrier_position: tuple[float, ...]
    carrier_neutral_position: tuple[float, ...]
    yaw_lift_branch: int | None
    projected_start_position: tuple[float, ...]
    projected_start_velocity: tuple[float, ...] | None
    projected_start_acceleration: tuple[float, ...] | None
    native_root_world_pose: Pose
    virtual_solver_root_world_pose: Pose
    solver_input_digest: str
    restore_context_digest: str


@dataclass(frozen=True, slots=True)
class ProjectionEnvelope:
    planning_state: ProjectedPlanningState
    context: ProjectionContext


TrajectoryRows: TypeAlias = tuple[tuple[float, ...], ...]


@dataclass(frozen=True, slots=True)
class SolverJointTrajectory:
    """Solver output wrapped with the request identity used to produce it."""

    request_id: str
    solver_input_digest: str
    joint_names: tuple[str, ...]
    position: TrajectoryRows
    velocity: TrajectoryRows | None = None
    acceleration: TrajectoryRows | None = None
    jerk: TrajectoryRows | None = None
    dt: float | None = None


@dataclass(frozen=True, slots=True)
class PhysicalJointTrajectory:
    """Restored physical trajectory with its exact observation provenance."""

    request_id: str
    robot_instance_id: str
    model_token: PhysicalModelToken
    observation_id: int | str
    generation: int
    world_revision: StateRevision
    simulation_epoch: StateRevision
    timestamp_s: float
    controller_epoch: StateRevision
    spec_digest: str
    solver_input_digest: str
    restore_context_digest: str
    native_root_world_pose: Pose
    joint_names: tuple[str, ...]
    position: TrajectoryRows
    velocity: TrajectoryRows | None = None
    acceleration: TrajectoryRows | None = None
    jerk: TrajectoryRows | None = None
    dt: float | None = None


_FLOAT_TOLERANCE = 1e-9
_AXIS_TOLERANCE = 1e-9
_POSE_TOLERANCE = 1e-6


def _error(
    code: ProjectionErrorCode,
    message: str,
    operation: str,
    *,
    request_id: str | None = None,
    robot_instance_id: str | None = None,
    expected_revision: StateRevision | None = None,
    actual_revision: StateRevision | None = None,
    expected_digest: str | None = None,
    actual_digest: str | None = None,
) -> Err[ProjectionError]:
    return Err(
        ProjectionError(
            code=code,
            message=message,
            operation=operation,
            request_id=request_id,
            robot_instance_id=robot_instance_id,
            expected_revision=expected_revision,
            actual_revision=actual_revision,
            expected_digest=expected_digest,
            actual_digest=actual_digest,
        )
    )


def _valid_name(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _valid_projection_capabilities(
    value: object,
) -> TypeGuard[ProjectionCapabilities]:
    return (
        isinstance(value, ProjectionCapabilities)
        and type(value.carrier_prefix_preserved) is bool
        and type(value.frozen_carrier_hold) is bool
        and type(value.planned_carrier_execution) is bool
    )


def _valid_revision(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        return False
    if isinstance(value, int):
        return value >= 0
    return bool(value.strip())


def _valid_observation_id(value: object) -> bool:
    return _valid_revision(value)


def _finite(value: object) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )


def _identity_transform(value: Transform) -> bool:
    position_ok = all(abs(component) <= _FLOAT_TOLERANCE for component in value.position)
    w, x, y, z = value.quaternion
    rotation_ok = (
        abs(abs(w) - 1.0) <= _FLOAT_TOLERANCE
        and abs(x) <= _FLOAT_TOLERANCE
        and abs(y) <= _FLOAT_TOLERANCE
        and abs(z) <= _FLOAT_TOLERANCE
    )
    return position_ok and rotation_ok


def _axis_sign(
    axis: tuple[float, float, float] | None,
    expected_index: int,
) -> float | None:
    if axis is None:
        return None
    expected = axis[expected_index]
    other = tuple(axis[index] for index in range(3) if index != expected_index)
    if (
        abs(abs(expected) - 1.0) > _AXIS_TOLERANCE
        or any(abs(component) > _AXIS_TOLERANCE for component in other)
    ):
        return None
    return 1.0 if expected > 0.0 else -1.0


def _joint_motion_transform(joint: PhysicalJointModel, position: float) -> Transform:
    axis = joint.axis
    if joint.kind is PhysicalJointKind.FIXED or axis is None:
        return Transform()
    if joint.kind is PhysicalJointKind.PRISMATIC:
        return Transform(
            position=(
                axis[0] * position,
                axis[1] * position,
                axis[2] * position,
            )
        )
    half_angle = 0.5 * position
    sine = math.sin(half_angle)
    return Transform(
        quaternion=(
            math.cos(half_angle),
            axis[0] * sine,
            axis[1] * sine,
            axis[2] * sine,
        )
    )


def _path_transform_at(
    path: tuple[PhysicalJointModel, ...],
    positions: dict[str, float],
) -> Transform:
    transform = Transform()
    for joint in path:
        transform = transform.compose(joint.parent_from_joint)
        transform = transform.compose(
            _joint_motion_transform(
                joint,
                positions.get(joint.joint_id, joint.neutral_position),
            )
        )
    return transform


def _path_transform(path: tuple[PhysicalJointModel, ...]) -> Transform:
    return _path_transform_at(path, {})


def _spec_path(spec: CompiledProjectionSpec) -> tuple[PhysicalJointModel, ...]:
    joint_by_id = {joint.joint_id: joint for joint in spec.physical_model.joints}
    return tuple(joint_by_id[joint_id] for joint_id in spec.carrier_joint_path)


def _poses_equivalent(first: Pose, second: Pose) -> bool:
    if first.frame_id != second.frame_id:
        return False
    position_close = all(
        abs(left - right) <= _POSE_TOLERANCE
        for left, right in zip(first.position, second.position, strict=False)
    )
    quaternion_dot = abs(
        sum(
            left * right
            for left, right in zip(first.quaternion, second.quaternion, strict=False)
        )
    )
    return position_close and abs(quaternion_dot - 1.0) <= _POSE_TOLERANCE


def _revision_text(value: StateRevision) -> str:
    return f"{type(value).__name__}:{value}"


def _float_text(value: float) -> str:
    return float(value).hex()


def _transform_text(value: Transform) -> tuple[str, ...]:
    return tuple(_float_text(component) for component in (*value.position, *value.quaternion))


def _projection_spec_digest(
    definition: ProjectionDefinition,
    kind: ProjectionKind,
    model_token: PhysicalModelToken,
    native_root_link: str,
    physical_joint_layout: tuple[str, ...],
    solver_joint_layout: tuple[str, ...],
    carrier_joint_path: tuple[str, ...],
    carrier_joint_ids: tuple[str, ...],
    carrier_neutral_positions: tuple[float, ...],
    carrier_axis_signs: tuple[float, ...],
    yaw_joint_id: str | None,
    yaw_period: float | None,
    solver_root_to_reference_neutral: Transform,
) -> str:
    parts = (
        "robot-planning-projection-v1",
        definition.reference_link,
        definition.carrier_mode.value,
        kind.value,
        model_token.model_id,
        _revision_text(model_token.revision),
        model_token.sha256,
        native_root_link,
        *physical_joint_layout,
        "solver-layout",
        *solver_joint_layout,
        "carrier-path",
        *carrier_joint_path,
        "carrier-semantics",
        *carrier_joint_ids,
        *(_float_text(value) for value in carrier_neutral_positions),
        *(_float_text(value) for value in carrier_axis_signs),
        yaw_joint_id or "",
        "" if yaw_period is None else _float_text(yaw_period),
        *_transform_text(solver_root_to_reference_neutral),
    )
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


def _reference_path(
    model: PhysicalRobotModel,
    reference_link: str,
) -> Result[tuple[PhysicalJointModel, ...], ProjectionError]:
    joint_by_child = {joint.child_link: joint for joint in model.joints}
    current_link = reference_link
    reversed_path: list[PhysicalJointModel] = []
    visited: set[str] = set()
    while current_link != model.native_root_link:
        if current_link in visited:
            return _error(
                ProjectionErrorCode.REFERENCE_PATH_INVALID,
                "reference-link path contains a cycle",
                "compile_projection",
            )
        visited.add(current_link)
        joint = joint_by_child.get(current_link)
        if joint is None:
            return _error(
                ProjectionErrorCode.REFERENCE_PATH_INVALID,
                "reference link is not reachable from the native root",
                "compile_projection",
            )
        reversed_path.append(joint)
        current_link = joint.parent_link
    return Ok(tuple(reversed(reversed_path)))


def _planar_carrier(
    path: tuple[PhysicalJointModel, ...],
) -> Result[
    tuple[
        tuple[PhysicalJointModel, PhysicalJointModel, PhysicalJointModel],
        tuple[float, float, float],
    ],
    ProjectionError,
]:
    movable = tuple(joint for joint in path if joint.kind is not PhysicalJointKind.FIXED)
    if len(movable) != 3:
        return _error(
            ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY,
            "reference-link carrier path must contain exactly three movable joints",
            "compile_projection",
        )
    first_movable = next(index for index, joint in enumerate(path) if joint in movable)
    last_movable = max(index for index, joint in enumerate(path) if joint in movable)
    if any(
        not _identity_transform(joint.parent_from_joint)
        for joint in path[first_movable : last_movable + 1]
    ):
        return _error(
            ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY,
            "planar carrier joints and interleaved fixed joints require identity origins",
            "compile_projection",
        )
    prismatic = tuple(
        joint for joint in movable if joint.kind is PhysicalJointKind.PRISMATIC
    )
    revolute = tuple(
        joint for joint in movable if joint.kind is PhysicalJointKind.REVOLUTE
    )
    if len(prismatic) != 2 or len(revolute) != 1 or movable[-1] is not revolute[0]:
        return _error(
            ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY,
            "planar carrier requires two translations followed by one yaw rotation",
            "compile_projection",
        )
    x_candidates = tuple(
        (joint, _axis_sign(joint.axis, 0)) for joint in prismatic
    )
    y_candidates = tuple(
        (joint, _axis_sign(joint.axis, 1)) for joint in prismatic
    )
    x_matches = tuple(item for item in x_candidates if item[1] is not None)
    y_matches = tuple(item for item in y_candidates if item[1] is not None)
    yaw = revolute[0]
    yaw_sign = _axis_sign(yaw.axis, 2)
    if len(x_matches) != 1 or len(y_matches) != 1:
        return _error(
            ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY,
            "planar carrier axes must be signed X, signed Y, and continuous signed Z",
            "compile_projection",
        )
    x_joint, x_sign = x_matches[0]
    y_joint, y_sign = y_matches[0]
    if (
        x_joint is y_joint
        or x_sign is None
        or y_sign is None
        or yaw_sign is None
        or yaw.periodicity.range is not PhysicalJointRange.CONTINUOUS
        or yaw.periodicity.period is None
    ):
        return _error(
            ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY,
            "planar carrier axes must be signed X, signed Y, and continuous signed Z",
            "compile_projection",
        )
    return Ok(
        (
            (x_joint, y_joint, yaw),
            (float(x_sign), float(y_sign), float(yaw_sign)),
        )
    )


def compile_projection(
    definition: object,
    physical_model: object,
    solver_joint_layout: object,
    solver_root_to_reference_neutral: object | None = None,
) -> Result[CompiledProjectionSpec, ProjectionError]:
    """Compile and lock one reference-link projection without name heuristics."""

    if (
        not isinstance(definition, ProjectionDefinition)
        or not _valid_name(definition.reference_link)
        or not isinstance(definition.carrier_mode, CarrierMode)
    ):
        return _error(
            ProjectionErrorCode.INVALID_DEFINITION,
            "projection definition requires a reference link and typed carrier mode",
            "compile_projection",
        )
    model_result = validate_physical_robot_model(physical_model)
    match model_result:
        case Err(physical_model_error):
            return _error(
                ProjectionErrorCode.INVALID_MODEL,
                physical_model_error.message,
                "compile_projection",
            )
        case Ok(model):
            pass
    if definition.reference_link not in model.links:
        return _error(
            ProjectionErrorCode.REFERENCE_LINK_NOT_FOUND,
            "projection reference link does not exist in the physical model",
            "compile_projection",
        )
    if (
        solver_root_to_reference_neutral is not None
        and not isinstance(solver_root_to_reference_neutral, Transform)
    ):
        return _error(
            ProjectionErrorCode.INVALID_DEFINITION,
            "solver neutral reference transform must be a Transform",
            "compile_projection",
        )
    physical_layout = tuple(
        joint.joint_id
        for joint in model.joints
        if joint.kind is not PhysicalJointKind.FIXED
    )
    if (
        not isinstance(solver_joint_layout, tuple)
        or any(not _valid_name(joint_id) for joint_id in solver_joint_layout)
        or len(solver_joint_layout) != len(set(solver_joint_layout))
        or any(joint_id not in physical_layout for joint_id in solver_joint_layout)
    ):
        return _error(
            ProjectionErrorCode.INVALID_SOLVER_LAYOUT,
            "solver joint layout must be a unique ordered subset of physical joints",
            "compile_projection",
        )
    path_result = _reference_path(model, definition.reference_link)
    match path_result:
        case Err(path_error):
            return Err(path_error)
        case Ok(path):
            pass
    neutral_transform = (
        _path_transform(path)
        if solver_root_to_reference_neutral is None
        else solver_root_to_reference_neutral
    )
    movable_path = tuple(
        joint for joint in path if joint.kind is not PhysicalJointKind.FIXED
    )
    if not movable_path:
        kind = ProjectionKind.IDENTITY
        carrier_ids: tuple[str, ...] = ()
        carrier_neutral: tuple[float, ...] = ()
        carrier_signs: tuple[float, ...] = ()
        yaw_joint_id: str | None = None
        yaw_period: float | None = None
    else:
        planar_result = _planar_carrier(path)
        match planar_result:
            case Err(planar_error):
                return Err(planar_error)
            case Ok((carrier_joints, carrier_signs)):
                pass
        kind = ProjectionKind.PLANAR_SE2
        carrier_ids = tuple(joint.joint_id for joint in carrier_joints)
        carrier_neutral = tuple(joint.neutral_position for joint in carrier_joints)
        yaw_joint_id = carrier_joints[2].joint_id
        yaw_period = carrier_joints[2].periodicity.period
        carrier_count = sum(
            joint_id in solver_joint_layout for joint_id in carrier_ids
        )
        required_count = len(carrier_ids)
        if (
            definition.carrier_mode is CarrierMode.PLANNED
            and carrier_count != required_count
        ) or (
            definition.carrier_mode is CarrierMode.FROZEN
            and carrier_count not in (0, required_count)
        ):
            return _error(
                ProjectionErrorCode.INVALID_SOLVER_LAYOUT,
                "solver layout must contain either the complete carrier group or none of it",
                "compile_projection",
            )
    carrier_path_ids = tuple(joint.joint_id for joint in path)
    digest = _projection_spec_digest(
        definition,
        kind,
        model.token,
        model.native_root_link,
        physical_layout,
        solver_joint_layout,
        carrier_path_ids,
        carrier_ids,
        carrier_neutral,
        carrier_signs,
        yaw_joint_id,
        yaw_period,
        neutral_transform,
    )
    return Ok(
        CompiledProjectionSpec(
            definition=definition,
            kind=kind,
            physical_model=model,
            model_token=model.token,
            native_root_link=model.native_root_link,
            physical_joint_layout=physical_layout,
            solver_joint_layout=solver_joint_layout,
            carrier_joint_path=carrier_path_ids,
            carrier_joint_ids=carrier_ids,
            carrier_neutral_positions=carrier_neutral,
            carrier_axis_signs=carrier_signs,
            yaw_joint_id=yaw_joint_id,
            yaw_period=yaw_period,
            solver_root_to_reference_neutral=neutral_transform,
            spec_digest=digest,
        )
    )


def _validated_spec(
    value: object,
    operation: str,
) -> Result[CompiledProjectionSpec, ProjectionError]:
    if not isinstance(value, CompiledProjectionSpec):
        return _error(
            ProjectionErrorCode.SPEC_MISMATCH,
            "projection operation requires a compiled projection spec",
            operation,
        )
    compiled_result = compile_projection(
        value.definition,
        value.physical_model,
        value.solver_joint_layout,
        value.solver_root_to_reference_neutral,
    )
    match compiled_result:
        case Err(error):
            return Err(error)
        case Ok(canonical):
            pass
    if canonical != value:
        return _error(
            ProjectionErrorCode.SPEC_MISMATCH,
            "compiled projection spec does not match its canonical model projection",
            operation,
            expected_digest=canonical.spec_digest,
            actual_digest=value.spec_digest,
        )
    return Ok(canonical)


def _snapshot_basis_valid(snapshot: object) -> TypeGuard[PhysicalRobotSnapshot]:
    if not isinstance(snapshot, PhysicalRobotSnapshot):
        return False
    observation_valid = (
        not isinstance(snapshot.observation_id, bool)
        and isinstance(snapshot.observation_id, (int, str))
        and (
            snapshot.observation_id >= 0
            if isinstance(snapshot.observation_id, int)
            else bool(snapshot.observation_id.strip())
        )
    )
    return (
        observation_valid
        and not isinstance(snapshot.generation, bool)
        and isinstance(snapshot.generation, int)
        and snapshot.generation >= 0
        and _valid_revision(snapshot.world_revision)
        and _valid_revision(snapshot.simulation_epoch)
        and _finite(snapshot.timestamp_s)
        and snapshot.timestamp_s >= 0.0
        and isinstance(snapshot.robots, tuple)
        and bool(snapshot.robots)
        and all(isinstance(state, PhysicalRobotState) for state in snapshot.robots)
        and all(_valid_name(state.robot_instance_id) for state in snapshot.robots)
        and len(tuple(state.robot_instance_id for state in snapshot.robots))
        == len(set(state.robot_instance_id for state in snapshot.robots))
    )


def _optional_vector(
    values: tuple[float | None, ...],
) -> tuple[float, ...] | None:
    if any(value is None for value in values):
        return None
    return tuple(float(value) for value in values if value is not None)


def _principal_periodic_delta(delta: float, period: float) -> float:
    half_period = 0.5 * period
    principal = (delta + half_period) % period - half_period
    if abs(principal + half_period) <= _FLOAT_TOLERANCE:
        return half_period
    return principal


def _periodic_branch(value: float, period: float) -> int:
    principal = _principal_periodic_delta(value, period)
    return round((value - principal) / period)


def _planning_input_digest(
    request_id: str,
    observation_id: int | str,
    generation: int,
    world_revision: StateRevision,
    simulation_epoch: StateRevision,
    timestamp_s: float,
    controller_epoch: StateRevision,
    robot_instance_id: str,
    spec: CompiledProjectionSpec,
    root_world_pose: Pose,
    position: tuple[float, ...],
    velocity: tuple[float, ...] | None,
    acceleration: tuple[float, ...] | None,
) -> str:
    velocity_text = (
        ("velocity:none",)
        if velocity is None
        else ("velocity", *(_float_text(value) for value in velocity))
    )
    acceleration_text = (
        ("acceleration:none",)
        if acceleration is None
        else ("acceleration", *(_float_text(value) for value in acceleration))
    )
    parts = (
        "robot-planning-input-v1",
        request_id,
        f"{type(observation_id).__name__}:{observation_id}",
        str(generation),
        _revision_text(world_revision),
        _revision_text(simulation_epoch),
        _float_text(timestamp_s),
        _revision_text(controller_epoch),
        robot_instance_id,
        spec.spec_digest,
        root_world_pose.frame_id.value,
        *_transform_text(root_world_pose.transform),
        *spec.solver_joint_layout,
        *(_float_text(value) for value in position),
        *velocity_text,
        *acceleration_text,
    )
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


def _optional_values_text(values: tuple[float | None, ...]) -> tuple[str, ...]:
    return tuple(
        "none" if value is None else _float_text(value)
        for value in values
    )


def _restore_basis_digest(
    request_id: str,
    robot_instance_id: str,
    observation_id: int | str,
    generation: int,
    world_revision: StateRevision,
    simulation_epoch: StateRevision,
    timestamp_s: float,
    state_revision: StateRevision,
    controller_epoch: StateRevision,
    model_token: PhysicalModelToken,
    spec_digest: str,
    physical_joint_layout: tuple[str, ...],
    solver_joint_layout: tuple[str, ...],
    captured_physical_position: tuple[float, ...],
    captured_physical_velocity: tuple[float | None, ...],
    captured_physical_acceleration: tuple[float | None, ...],
    captured_carrier_position: tuple[float, ...],
    carrier_neutral_position: tuple[float, ...],
    yaw_lift_branch: int | None,
    projected_start_position: tuple[float, ...],
    projected_start_velocity: tuple[float, ...] | None,
    projected_start_acceleration: tuple[float, ...] | None,
    native_root_world_pose: Pose,
    virtual_solver_root_world_pose: Pose,
    solver_input_digest: str,
) -> str:
    projected_velocity_text = (
        ("none",)
        if projected_start_velocity is None
        else tuple(_float_text(value) for value in projected_start_velocity)
    )
    projected_acceleration_text = (
        ("none",)
        if projected_start_acceleration is None
        else tuple(_float_text(value) for value in projected_start_acceleration)
    )
    parts = (
        "robot-projection-restore-context-v1",
        request_id,
        robot_instance_id,
        f"{type(observation_id).__name__}:{observation_id}",
        str(generation),
        _revision_text(world_revision),
        _revision_text(simulation_epoch),
        _float_text(timestamp_s),
        _revision_text(state_revision),
        _revision_text(controller_epoch),
        model_token.model_id,
        _revision_text(model_token.revision),
        model_token.sha256,
        spec_digest,
        "physical-layout",
        *physical_joint_layout,
        "solver-layout",
        *solver_joint_layout,
        "captured-position",
        *(_float_text(value) for value in captured_physical_position),
        "captured-velocity",
        *_optional_values_text(captured_physical_velocity),
        "captured-acceleration",
        *_optional_values_text(captured_physical_acceleration),
        "captured-carrier",
        *(_float_text(value) for value in captured_carrier_position),
        "carrier-neutral",
        *(_float_text(value) for value in carrier_neutral_position),
        "yaw-branch",
        "none" if yaw_lift_branch is None else str(yaw_lift_branch),
        "projected-position",
        *(_float_text(value) for value in projected_start_position),
        "projected-velocity",
        *projected_velocity_text,
        "projected-acceleration",
        *projected_acceleration_text,
        "native-root",
        native_root_world_pose.frame_id.value,
        *_transform_text(native_root_world_pose.transform),
        "virtual-root",
        virtual_solver_root_world_pose.frame_id.value,
        *_transform_text(virtual_solver_root_world_pose.transform),
        solver_input_digest,
    )
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


def _selected_yaw_position(
    spec: CompiledProjectionSpec,
    state: PhysicalRobotState,
    periodic_lifts: object,
) -> Result[tuple[float | None, int | None], ProjectionError]:
    if spec.yaw_joint_id is None or spec.yaw_period is None:
        if periodic_lifts != ():
            return _error(
                ProjectionErrorCode.PERIODIC_LIFT_MISMATCH,
                "identity projection does not accept periodic carrier lifts",
                "project_robot_state",
                robot_instance_id=state.robot_instance_id,
            )
        return Ok((None, None))
    if (
        not isinstance(periodic_lifts, tuple)
        or any(not isinstance(lift, PeriodicJointLift) for lift in periodic_lifts)
        or len(tuple(lift.joint_id for lift in periodic_lifts))
        != len(set(lift.joint_id for lift in periodic_lifts))
        or any(lift.joint_id != spec.yaw_joint_id for lift in periodic_lifts)
    ):
        return _error(
            ProjectionErrorCode.PERIODIC_LIFT_MISMATCH,
            "periodic lifts must uniquely identify the compiled yaw joint",
            "project_robot_state",
            robot_instance_id=state.robot_instance_id,
        )
    joint_state = next(
        joint for joint in state.joints if joint.joint_id == spec.yaw_joint_id
    )
    joint_model = next(
        joint
        for joint in spec.physical_model.joints
        if joint.joint_id == spec.yaw_joint_id
    )
    lift = periodic_lifts[0] if periodic_lifts else None
    if lift is not None and (
        not _finite(lift.unwrapped_position)
        or lift.state_revision != state.state_revision
        or lift.controller_epoch != state.controller_epoch
    ):
        return _error(
            ProjectionErrorCode.PERIODIC_LIFT_MISMATCH,
            "periodic lift does not match the exact robot state basis",
            "project_robot_state",
            robot_instance_id=state.robot_instance_id,
            expected_revision=state.state_revision,
            actual_revision=lift.state_revision,
        )
    if (
        joint_model.periodicity.reported_as
        is PhysicalJointPositionReporting.WRAPPED
        and spec.definition.carrier_mode is CarrierMode.PLANNED
        and lift is None
    ):
        return _error(
            ProjectionErrorCode.PERIODIC_LIFT_REQUIRED,
            "planned wrapped yaw requires an exact middleware-provided lift",
            "project_robot_state",
            robot_instance_id=state.robot_instance_id,
            expected_revision=state.state_revision,
        )
    if (
        joint_model.periodicity.reported_as
        is PhysicalJointPositionReporting.UNBOUNDED
        and lift is not None
        and abs(lift.unwrapped_position - joint_state.position) > _FLOAT_TOLERANCE
    ):
        return _error(
            ProjectionErrorCode.PERIODIC_LIFT_MISMATCH,
            "unbounded yaw lift must exactly match the published coordinate",
            "project_robot_state",
            robot_instance_id=state.robot_instance_id,
        )
    if (
        joint_model.periodicity.reported_as
        is PhysicalJointPositionReporting.WRAPPED
        and lift is not None
        and abs(
            _principal_periodic_delta(
                lift.unwrapped_position - joint_state.position,
                spec.yaw_period,
            )
        )
        > _FLOAT_TOLERANCE
    ):
        return _error(
            ProjectionErrorCode.PERIODIC_LIFT_MISMATCH,
            "wrapped yaw lift must be congruent with the published coordinate",
            "project_robot_state",
            robot_instance_id=state.robot_instance_id,
        )
    selected = lift.unwrapped_position if lift is not None else joint_state.position
    branch = (
        _periodic_branch(selected, spec.yaw_period)
        if lift is not None
        or joint_model.periodicity.reported_as
        is PhysicalJointPositionReporting.UNBOUNDED
        else None
    )
    return Ok((selected, branch))


def _carrier_is_settled(
    spec: CompiledProjectionSpec,
    state_by_joint: dict[str, PhysicalJointState],
) -> bool:
    for joint_id in spec.carrier_joint_ids:
        joint_state = state_by_joint[joint_id]
        velocity = joint_state.velocity
        acceleration = joint_state.acceleration
        if (
            velocity is None
            or acceleration is None
            or not _finite(velocity)
            or not _finite(acceleration)
            or abs(velocity) > _FLOAT_TOLERANCE
            or abs(acceleration) > _FLOAT_TOLERANCE
        ):
            return False
    return True


def _projected_derivative_values(
    spec: CompiledProjectionSpec,
    captured_position_by_joint: dict[str, float],
    physical_derivative_by_joint: dict[str, float | None],
) -> tuple[float | None, ...]:
    carrier_derivative_by_joint: dict[str, float | None] = {}
    if spec.definition.carrier_mode is CarrierMode.FROZEN:
        carrier_derivative_by_joint = {
            joint_id: 0.0 for joint_id in spec.carrier_joint_ids
        }
    elif spec.carrier_joint_ids:
        physical_carrier_derivative = tuple(
            physical_derivative_by_joint[joint_id]
            for joint_id in spec.carrier_joint_ids
        )
        if any(value is None for value in physical_carrier_derivative):
            carrier_derivative_by_joint = {
                joint_id: None for joint_id in spec.carrier_joint_ids
            }
        else:
            captured_carrier = tuple(
                captured_position_by_joint[joint_id]
                for joint_id in spec.carrier_joint_ids
            )
            projected_carrier = _inverse_rotate_carrier_derivative(
                tuple(
                    float(value)
                    for value in physical_carrier_derivative
                    if value is not None
                ),  # type: ignore[arg-type]
                spec.carrier_axis_signs,  # type: ignore[arg-type]
                _carrier_anchor_yaw(spec, captured_carrier),
            )
            carrier_derivative_by_joint = dict(
                zip(spec.carrier_joint_ids, projected_carrier, strict=False)
            )
    return tuple(
        carrier_derivative_by_joint[joint_id]
        if joint_id in carrier_derivative_by_joint
        else physical_derivative_by_joint[joint_id]
        for joint_id in spec.solver_joint_layout
    )


def project_robot_state(
    request_id: object,
    snapshot: object,
    robot_instance_id: object,
    spec: object,
    *,
    capabilities: ProjectionCapabilities | None = None,
    periodic_lifts: object = (),
) -> Result[ProjectionEnvelope, ProjectionError]:
    """Create one ordinary planning view and its request-local inverse context."""

    capabilities = ProjectionCapabilities() if capabilities is None else capabilities
    if (
        not isinstance(request_id, str)
        or not request_id.strip()
        or not isinstance(robot_instance_id, str)
        or not robot_instance_id.strip()
    ):
        return _error(
            ProjectionErrorCode.INVALID_DEFINITION,
            "projection request and robot instance ids must be non-empty strings",
            "project_robot_state",
        )
    spec_result = _validated_spec(spec, "project_robot_state")
    match spec_result:
        case Err(spec_error):
            return Err(spec_error)
        case Ok(compiled):
            pass
    if not _valid_projection_capabilities(capabilities):
        return _error(
            ProjectionErrorCode.INVALID_CAPABILITIES,
            "every projection capability must be an explicit boolean",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
        )
    if (
        compiled.definition.carrier_mode is CarrierMode.PLANNED
        and not capabilities.planned_carrier_execution
    ):
        return _error(
            ProjectionErrorCode.PLANNED_EXECUTION_UNSUPPORTED,
            "planned carrier projection requires atomic carrier execution capability",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
        )
    if not _snapshot_basis_valid(snapshot):
        return _error(
            ProjectionErrorCode.SNAPSHOT_INVALID,
            "physical robot snapshot has an invalid atomic basis",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
        )
    matching_states = tuple(
        state for state in snapshot.robots if state.robot_instance_id == robot_instance_id
    )
    if len(matching_states) != 1:
        return _error(
            ProjectionErrorCode.ROBOT_NOT_FOUND,
            "snapshot must contain exactly one requested robot instance",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
        )
    state = matching_states[0]
    state_result = validate_physical_robot_state(state, compiled.physical_model)
    match state_result:
        case Err(state_error):
            code = (
                ProjectionErrorCode.MODEL_MISMATCH
                if state.model_token != compiled.model_token
                else ProjectionErrorCode.SNAPSHOT_INVALID
            )
            return _error(
                code,
                state_error.message,
                "project_robot_state",
                request_id=request_id,
                robot_instance_id=robot_instance_id,
            )
        case Ok(valid_state):
            pass
    if valid_state.model_token != compiled.model_token:
        return _error(
            ProjectionErrorCode.MODEL_MISMATCH,
            "physical robot state model token does not match the compiled projection",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
            expected_digest=compiled.model_token.sha256,
            actual_digest=valid_state.model_token.sha256,
        )
    if valid_state.state_revision != snapshot.world_revision:
        return _error(
            ProjectionErrorCode.REVISION_MISMATCH,
            "robot state revision must exactly equal the snapshot world revision",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
            expected_revision=snapshot.world_revision,
            actual_revision=valid_state.state_revision,
        )
    yaw_result = _selected_yaw_position(compiled, valid_state, periodic_lifts)
    match yaw_result:
        case Err(yaw_error):
            return Err(yaw_error)
        case Ok((selected_yaw, yaw_branch)):
            pass
    state_by_joint = {joint.joint_id: joint for joint in valid_state.joints}
    if (
        compiled.definition.carrier_mode is CarrierMode.FROZEN
        and compiled.carrier_joint_ids
        and not _carrier_is_settled(compiled, state_by_joint)
    ):
        return _error(
            ProjectionErrorCode.CARRIER_NOT_SETTLED,
            "frozen carrier projection requires observed zero velocity and acceleration",
            "project_robot_state",
            request_id=request_id,
            robot_instance_id=robot_instance_id,
            expected_revision=snapshot.world_revision,
            actual_revision=valid_state.state_revision,
        )
    captured_position = tuple(
        float(selected_yaw)
        if joint_id == compiled.yaw_joint_id and selected_yaw is not None
        else float(state_by_joint[joint_id].position)
        for joint_id in compiled.physical_joint_layout
    )
    captured_velocity = tuple(
        state_by_joint[joint_id].velocity
        for joint_id in compiled.physical_joint_layout
    )
    captured_acceleration = tuple(
        state_by_joint[joint_id].acceleration
        for joint_id in compiled.physical_joint_layout
    )
    neutral_by_joint: dict[str, float] = dict(
        zip(compiled.carrier_joint_ids, compiled.carrier_neutral_positions, strict=False)
    )
    captured_by_joint: dict[str, float] = dict(
        zip(compiled.physical_joint_layout, captured_position, strict=False)
    )
    captured_velocity_by_joint = dict(
        zip(compiled.physical_joint_layout, captured_velocity, strict=False)
    )
    captured_acceleration_by_joint = dict(
        zip(compiled.physical_joint_layout, captured_acceleration, strict=False)
    )
    projected_position: tuple[float, ...] = tuple(
        neutral_by_joint[joint_id]
        if joint_id in neutral_by_joint
        else captured_by_joint[joint_id]
        for joint_id in compiled.solver_joint_layout
    )
    projected_velocity_values = _projected_derivative_values(
        compiled,
        captured_by_joint,
        captured_velocity_by_joint,
    )
    projected_acceleration_values = _projected_derivative_values(
        compiled,
        captured_by_joint,
        captured_acceleration_by_joint,
    )
    projected_velocity = _optional_vector(projected_velocity_values)
    projected_acceleration = _optional_vector(projected_acceleration_values)
    if (
        compiled.kind is ProjectionKind.IDENTITY
        and compiled.definition.reference_link == compiled.native_root_link
        and _identity_transform(compiled.solver_root_to_reference_neutral)
    ):
        virtual_root = valid_state.native_root_world_pose
    else:
        if compiled.definition.reference_link == compiled.native_root_link:
            reference_pose = valid_state.native_root_world_pose
        else:
            reference_poses = tuple(
                link_pose.world_pose
                for link_pose in valid_state.link_world_poses
                if link_pose.link_id == compiled.definition.reference_link
            )
            if len(reference_poses) != 1:
                return _error(
                    ProjectionErrorCode.REFERENCE_POSE_MISSING,
                    "physical state must contain the compiled reference-link world pose",
                    "project_robot_state",
                    request_id=request_id,
                    robot_instance_id=robot_instance_id,
                )
            reference_pose = reference_poses[0]
            expected_reference_pose = valid_state.native_root_world_pose.compose(
                _path_transform_at(
                    _spec_path(compiled),
                    captured_by_joint,
                )
            )
            if not _poses_equivalent(reference_pose, expected_reference_pose):
                return _error(
                    ProjectionErrorCode.SNAPSHOT_INVALID,
                    "reference-link pose does not match root, model, and physical joints",
                    "project_robot_state",
                    request_id=request_id,
                    robot_instance_id=robot_instance_id,
                    expected_revision=snapshot.world_revision,
                    actual_revision=valid_state.state_revision,
                )
        virtual_root = reference_pose.compose(
            compiled.solver_root_to_reference_neutral.inverse()
        )
    input_digest = _planning_input_digest(
        request_id,
        snapshot.observation_id,
        snapshot.generation,
        snapshot.world_revision,
        snapshot.simulation_epoch,
        snapshot.timestamp_s,
        valid_state.controller_epoch,
        robot_instance_id,
        compiled,
        virtual_root,
        projected_position,
        projected_velocity,
        projected_acceleration,
    )
    captured_carrier = tuple(
        captured_by_joint[joint_id] for joint_id in compiled.carrier_joint_ids
    )
    restore_context_digest = _restore_basis_digest(
        request_id,
        robot_instance_id,
        snapshot.observation_id,
        snapshot.generation,
        snapshot.world_revision,
        snapshot.simulation_epoch,
        snapshot.timestamp_s,
        valid_state.state_revision,
        valid_state.controller_epoch,
        valid_state.model_token,
        compiled.spec_digest,
        compiled.physical_joint_layout,
        compiled.solver_joint_layout,
        captured_position,
        captured_velocity,
        captured_acceleration,
        captured_carrier,
        compiled.carrier_neutral_positions,
        yaw_branch,
        projected_position,
        projected_velocity,
        projected_acceleration,
        valid_state.native_root_world_pose,
        virtual_root,
        input_digest,
    )
    planning_state = ProjectedPlanningState(
        robot_instance_id=robot_instance_id,
        root_world_pose=virtual_root,
        joints=PlanningJointState(
            joint_names=compiled.solver_joint_layout,
            position=projected_position,
            velocity=projected_velocity,
            acceleration=projected_acceleration,
            revision=snapshot.world_revision,
        ),
    )
    context = ProjectionContext(
        request_id=request_id,
        robot_instance_id=robot_instance_id,
        observation_id=snapshot.observation_id,
        generation=snapshot.generation,
        world_revision=snapshot.world_revision,
        simulation_epoch=snapshot.simulation_epoch,
        timestamp_s=snapshot.timestamp_s,
        state_revision=valid_state.state_revision,
        controller_epoch=valid_state.controller_epoch,
        model_token=valid_state.model_token,
        spec_digest=compiled.spec_digest,
        physical_joint_layout=compiled.physical_joint_layout,
        solver_joint_layout=compiled.solver_joint_layout,
        captured_physical_position=captured_position,
        captured_physical_velocity=captured_velocity,
        captured_physical_acceleration=captured_acceleration,
        captured_carrier_position=captured_carrier,
        carrier_neutral_position=compiled.carrier_neutral_positions,
        yaw_lift_branch=yaw_branch,
        projected_start_position=projected_position,
        projected_start_velocity=projected_velocity,
        projected_start_acceleration=projected_acceleration,
        native_root_world_pose=valid_state.native_root_world_pose,
        virtual_solver_root_world_pose=virtual_root,
        solver_input_digest=input_digest,
        restore_context_digest=restore_context_digest,
    )
    return Ok(ProjectionEnvelope(planning_state=planning_state, context=context))


def _validated_context(
    value: object,
    spec: CompiledProjectionSpec,
) -> Result[ProjectionContext, ProjectionError]:
    if not isinstance(value, ProjectionContext):
        return _error(
            ProjectionErrorCode.REQUEST_MISMATCH,
            "trajectory restore requires a request-local projection context",
            "restore_trajectory",
        )
    context = value
    tuple_fields = (
        context.physical_joint_layout,
        context.solver_joint_layout,
        context.captured_physical_position,
        context.captured_physical_velocity,
        context.captured_physical_acceleration,
        context.captured_carrier_position,
        context.carrier_neutral_position,
        context.projected_start_position,
    )
    if any(not isinstance(field, tuple) for field in tuple_fields) or any(
        field is not None and not isinstance(field, tuple)
        for field in (
            context.projected_start_velocity,
            context.projected_start_acceleration,
        )
    ):
        return _error(
            ProjectionErrorCode.REQUEST_MISMATCH,
            "projection context layouts and vectors must be immutable tuples",
            "restore_trajectory",
            request_id=(context.request_id if _valid_name(context.request_id) else None),
            robot_instance_id=(
                context.robot_instance_id
                if _valid_name(context.robot_instance_id)
                else None
            ),
        )
    expected_lengths = (
        len(context.captured_physical_position),
        len(context.captured_physical_velocity),
        len(context.captured_physical_acceleration),
    )
    physical_length = len(spec.physical_joint_layout)
    if (
        not _valid_name(context.request_id)
        or not _valid_name(context.robot_instance_id)
        or context.model_token != spec.model_token
        or context.spec_digest != spec.spec_digest
        or context.physical_joint_layout != spec.physical_joint_layout
        or context.solver_joint_layout != spec.solver_joint_layout
        or context.carrier_neutral_position != spec.carrier_neutral_positions
        or len(context.captured_carrier_position) != len(spec.carrier_joint_ids)
        or any(length != physical_length for length in expected_lengths)
        or any(not _finite(value) for value in context.captured_physical_position)
        or any(
            value is not None and not _finite(value)
            for value in context.captured_physical_velocity
        )
        or any(
            value is not None and not _finite(value)
            for value in context.captured_physical_acceleration
        )
        or len(context.projected_start_position) != len(spec.solver_joint_layout)
        or any(not _finite(value) for value in context.projected_start_position)
        or (
            context.projected_start_velocity is not None
            and (
                len(context.projected_start_velocity) != len(spec.solver_joint_layout)
                or any(not _finite(value) for value in context.projected_start_velocity)
            )
        )
        or (
            context.projected_start_acceleration is not None
            and (
                len(context.projected_start_acceleration)
                != len(spec.solver_joint_layout)
                or any(
                    not _finite(value)
                    for value in context.projected_start_acceleration
                )
            )
        )
        or not _valid_revision(context.world_revision)
        or context.state_revision != context.world_revision
        or not _valid_revision(context.simulation_epoch)
        or not _valid_revision(context.controller_epoch)
        or not _valid_observation_id(context.observation_id)
        or isinstance(context.generation, bool)
        or not isinstance(context.generation, int)
        or context.generation < 0
        or not _finite(context.timestamp_s)
        or context.timestamp_s < 0.0
        or (
            context.yaw_lift_branch is not None
            and (
                isinstance(context.yaw_lift_branch, bool)
                or not isinstance(context.yaw_lift_branch, int)
            )
        )
        or not isinstance(context.native_root_world_pose, Pose)
        or not isinstance(context.virtual_solver_root_world_pose, Pose)
        or context.native_root_world_pose.frame_id
        != context.virtual_solver_root_world_pose.frame_id
    ):
        return _error(
            ProjectionErrorCode.REQUEST_MISMATCH,
            "projection context does not exactly match its compiled request basis",
            "restore_trajectory",
            request_id=context.request_id,
            robot_instance_id=context.robot_instance_id,
            expected_revision=context.world_revision,
            actual_revision=context.state_revision,
            expected_digest=spec.spec_digest,
            actual_digest=context.spec_digest,
        )
    physical_position_by_joint = dict(
        zip(spec.physical_joint_layout, context.captured_physical_position, strict=False)
    )
    physical_velocity_by_joint = dict(
        zip(spec.physical_joint_layout, context.captured_physical_velocity, strict=False)
    )
    physical_acceleration_by_joint = dict(
        zip(spec.physical_joint_layout, context.captured_physical_acceleration, strict=False)
    )
    neutral_by_joint = dict(
        zip(spec.carrier_joint_ids, spec.carrier_neutral_positions, strict=False)
    )
    expected_carrier = tuple(
        physical_position_by_joint[joint_id]
        for joint_id in spec.carrier_joint_ids
    )
    expected_projected_position = tuple(
        neutral_by_joint[joint_id]
        if joint_id in neutral_by_joint
        else physical_position_by_joint[joint_id]
        for joint_id in spec.solver_joint_layout
    )
    expected_projected_velocity = _optional_vector(
        _projected_derivative_values(
            spec,
            physical_position_by_joint,
            physical_velocity_by_joint,
        )
    )
    expected_projected_acceleration = _optional_vector(
        _projected_derivative_values(
            spec,
            physical_position_by_joint,
            physical_acceleration_by_joint,
        )
    )
    expected_reference_pose = context.native_root_world_pose.compose(
        _path_transform_at(
            _spec_path(spec),
            physical_position_by_joint,
        )
    )
    expected_virtual_root = expected_reference_pose.compose(
        spec.solver_root_to_reference_neutral.inverse()
    )
    yaw_branch_valid = True
    if spec.yaw_joint_id is None or spec.yaw_period is None:
        yaw_branch_valid = context.yaw_lift_branch is None
    elif context.yaw_lift_branch is None:
        yaw_model = next(
            joint
            for joint in spec.physical_model.joints
            if joint.joint_id == spec.yaw_joint_id
        )
        yaw_branch_valid = (
            spec.definition.carrier_mode is CarrierMode.FROZEN
            and yaw_model.periodicity.reported_as
            is PhysicalJointPositionReporting.WRAPPED
        )
    else:
        yaw_branch_valid = context.yaw_lift_branch == _periodic_branch(
            physical_position_by_joint[spec.yaw_joint_id],
            spec.yaw_period,
        )
    if (
        context.captured_carrier_position != expected_carrier
        or context.projected_start_position != expected_projected_position
        or context.projected_start_velocity != expected_projected_velocity
        or context.projected_start_acceleration != expected_projected_acceleration
        or not _poses_equivalent(
            context.virtual_solver_root_world_pose,
            expected_virtual_root,
        )
        or not yaw_branch_valid
    ):
        return _error(
            ProjectionErrorCode.REQUEST_MISMATCH,
            "projection context inverse basis is inconsistent with its planning view",
            "restore_trajectory",
            request_id=context.request_id,
            robot_instance_id=context.robot_instance_id,
            expected_digest=spec.spec_digest,
            actual_digest=context.spec_digest,
        )
    expected_input_digest = _planning_input_digest(
        context.request_id,
        context.observation_id,
        context.generation,
        context.world_revision,
        context.simulation_epoch,
        context.timestamp_s,
        context.controller_epoch,
        context.robot_instance_id,
        spec,
        context.virtual_solver_root_world_pose,
        context.projected_start_position,
        context.projected_start_velocity,
        context.projected_start_acceleration,
    )
    if context.solver_input_digest != expected_input_digest:
        return _error(
            ProjectionErrorCode.INPUT_DIGEST_MISMATCH,
            "projection context input digest does not authenticate its planning view",
            "restore_trajectory",
            request_id=context.request_id,
            robot_instance_id=context.robot_instance_id,
            expected_digest=expected_input_digest,
            actual_digest=context.solver_input_digest,
        )
    expected_context_digest = _restore_basis_digest(
        context.request_id,
        context.robot_instance_id,
        context.observation_id,
        context.generation,
        context.world_revision,
        context.simulation_epoch,
        context.timestamp_s,
        context.state_revision,
        context.controller_epoch,
        context.model_token,
        context.spec_digest,
        context.physical_joint_layout,
        context.solver_joint_layout,
        context.captured_physical_position,
        context.captured_physical_velocity,
        context.captured_physical_acceleration,
        context.captured_carrier_position,
        context.carrier_neutral_position,
        context.yaw_lift_branch,
        context.projected_start_position,
        context.projected_start_velocity,
        context.projected_start_acceleration,
        context.native_root_world_pose,
        context.virtual_solver_root_world_pose,
        context.solver_input_digest,
    )
    if context.restore_context_digest != expected_context_digest:
        return _error(
            ProjectionErrorCode.CONTEXT_DIGEST_MISMATCH,
            "projection context digest does not authenticate its restore basis",
            "restore_trajectory",
            request_id=context.request_id,
            robot_instance_id=context.robot_instance_id,
            expected_digest=expected_context_digest,
            actual_digest=context.restore_context_digest,
        )
    return Ok(context)


def _valid_rows(
    rows: object,
    *,
    width: int,
    count: int | None = None,
) -> bool:
    return (
        isinstance(rows, tuple)
        and (count is None or len(rows) == count)
        and all(
            isinstance(row, tuple)
            and len(row) == width
            and all(_finite(value) for value in row)
            for row in rows
        )
    )


def _vectors_close(first: tuple[float, ...], second: tuple[float, ...]) -> bool:
    return len(first) == len(second) and all(
        abs(left - right) <= _POSE_TOLERANCE
        for left, right in zip(first, second, strict=False)
    )


def _validated_trajectory(
    value: object,
    context: ProjectionContext,
) -> Result[SolverJointTrajectory, ProjectionError]:
    if not isinstance(value, SolverJointTrajectory):
        return _error(
            ProjectionErrorCode.TRAJECTORY_INVALID,
            "restore input must be a solver trajectory envelope",
            "restore_trajectory",
            request_id=context.request_id,
            robot_instance_id=context.robot_instance_id,
        )
    trajectory = value
    if trajectory.request_id != context.request_id:
        return _error(
            ProjectionErrorCode.REQUEST_MISMATCH,
            "solver trajectory request id does not match its projection context",
            "restore_trajectory",
            request_id=trajectory.request_id,
            robot_instance_id=context.robot_instance_id,
        )
    if trajectory.solver_input_digest != context.solver_input_digest:
        return _error(
            ProjectionErrorCode.INPUT_DIGEST_MISMATCH,
            "solver trajectory input digest does not match its projection context",
            "restore_trajectory",
            request_id=trajectory.request_id,
            robot_instance_id=context.robot_instance_id,
            expected_digest=context.solver_input_digest,
            actual_digest=trajectory.solver_input_digest,
        )
    width = len(context.solver_joint_layout)
    if (
        trajectory.joint_names != context.solver_joint_layout
        or not _valid_rows(trajectory.position, width=width)
        or not trajectory.position
    ):
        return _error(
            ProjectionErrorCode.JOINT_LAYOUT_MISMATCH,
            "solver trajectory must use the exact non-empty projected joint layout",
            "restore_trajectory",
            request_id=trajectory.request_id,
            robot_instance_id=context.robot_instance_id,
        )
    waypoint_count = len(trajectory.position)
    if any(
        rows is not None
        and not _valid_rows(rows, width=width, count=waypoint_count)
        for rows in (trajectory.velocity, trajectory.acceleration, trajectory.jerk)
    ) or (
        trajectory.dt is not None
        and (not _finite(trajectory.dt) or trajectory.dt <= 0.0)
    ):
        return _error(
            ProjectionErrorCode.TRAJECTORY_INVALID,
            "trajectory derivatives, waypoint counts, and dt must be finite and aligned",
            "restore_trajectory",
            request_id=trajectory.request_id,
            robot_instance_id=context.robot_instance_id,
        )
    velocity_continuous = (
        trajectory.velocity is None
        or context.projected_start_velocity is None
        or _vectors_close(
            trajectory.velocity[0],
            context.projected_start_velocity,
        )
    )
    acceleration_continuous = (
        trajectory.acceleration is None
        or context.projected_start_acceleration is None
        or _vectors_close(
            trajectory.acceleration[0],
            context.projected_start_acceleration,
        )
    )
    if (
        not _vectors_close(
            trajectory.position[0],
            context.projected_start_position,
        )
        or not velocity_continuous
        or not acceleration_continuous
    ):
        return _error(
            ProjectionErrorCode.TRAJECTORY_DISCONTINUITY,
            "solver trajectory first waypoint does not match its projected start state",
            "restore_trajectory",
            request_id=trajectory.request_id,
            robot_instance_id=context.robot_instance_id,
        )
    return Ok(trajectory)


def _frozen_carrier_unchanged(
    spec: CompiledProjectionSpec,
    trajectory: SolverJointTrajectory,
) -> bool:
    index_by_joint = {
        joint_id: index for index, joint_id in enumerate(trajectory.joint_names)
    }
    carrier_indices = tuple(
        (index_by_joint[joint_id], neutral)
        for joint_id, neutral in zip(
            spec.carrier_joint_ids,
            spec.carrier_neutral_positions, strict=False,
        )
        if joint_id in index_by_joint
    )
    position_ok = all(
        abs(row[index] - neutral) <= _FLOAT_TOLERANCE
        for row in trajectory.position
        for index, neutral in carrier_indices
    )
    derivatives_ok = all(
        rows is None
        or all(
            abs(row[index]) <= _FLOAT_TOLERANCE
            for row in rows
            for index, _neutral in carrier_indices
        )
        for rows in (trajectory.velocity, trajectory.acceleration, trajectory.jerk)
    )
    return position_ok and derivatives_ok


def _unwrap_periodic_rows(
    trajectory: SolverJointTrajectory,
    yaw_index: int,
    anchor: float,
    period: float,
) -> tuple[tuple[float, ...], ...]:
    result: list[tuple[float, ...]] = []
    previous = anchor
    for row in trajectory.position:
        lifted = previous + _principal_periodic_delta(row[yaw_index] - previous, period)
        result.append(
            tuple(lifted if index == yaw_index else value for index, value in enumerate(row))
        )
        previous = lifted
    return tuple(result)


def _turn_intent(
    value: object,
    yaw_joint_id: str | None,
) -> Result[int, ProjectionError]:
    if not isinstance(value, tuple):
        return _error(
            ProjectionErrorCode.IMPLICIT_FULL_TURN,
            "periodic turn intents must be an immutable tuple",
            "restore_trajectory",
        )
    if yaw_joint_id is None:
        if value:
            return _error(
                ProjectionErrorCode.IMPLICIT_FULL_TURN,
                "identity projection cannot authorize periodic carrier turns",
                "restore_trajectory",
            )
        return Ok(0)
    if (
        len(value) > 1
        or any(not isinstance(intent, PeriodicTurnIntent) for intent in value)
        or any(intent.joint_id != yaw_joint_id for intent in value)
        or any(
            isinstance(intent.turn_count, bool)
            or not isinstance(intent.turn_count, int)
            for intent in value
        )
    ):
        return _error(
            ProjectionErrorCode.IMPLICIT_FULL_TURN,
            "turn intent must explicitly identify the compiled yaw joint",
            "restore_trajectory",
        )
    return Ok(value[0].turn_count if value else 0)


def _se2_compose(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> tuple[float, float, float]:
    cosine = math.cos(first[2])
    sine = math.sin(first[2])
    return (
        first[0] + cosine * second[0] - sine * second[1],
        first[1] + sine * second[0] + cosine * second[1],
        first[2] + second[2],
    )


def _se2_inverse(
    value: tuple[float, float, float],
) -> tuple[float, float, float]:
    cosine = math.cos(value[2])
    sine = math.sin(value[2])
    return (
        -cosine * value[0] - sine * value[1],
        sine * value[0] - cosine * value[1],
        -value[2],
    )


def _semantic_carrier(
    values: tuple[float, float, float],
    signs: tuple[float, float, float],
) -> tuple[float, float, float]:
    return tuple(sign * value for sign, value in zip(signs, values, strict=False))  # type: ignore[return-value]


def _joint_carrier(
    values: tuple[float, float, float],
    signs: tuple[float, float, float],
) -> tuple[float, float, float]:
    return tuple(value / sign for sign, value in zip(signs, values, strict=False))  # type: ignore[return-value]


def _rotate_carrier_derivative(
    values: tuple[float, float, float],
    signs: tuple[float, float, float],
    anchor_yaw: float,
) -> tuple[float, float, float]:
    semantic = _semantic_carrier(values, signs)
    cosine = math.cos(anchor_yaw)
    sine = math.sin(anchor_yaw)
    rotated = (
        cosine * semantic[0] - sine * semantic[1],
        sine * semantic[0] + cosine * semantic[1],
        semantic[2],
    )
    return _joint_carrier(rotated, signs)


def _inverse_rotate_carrier_derivative(
    values: tuple[float, float, float],
    signs: tuple[float, float, float],
    anchor_yaw: float,
) -> tuple[float, float, float]:
    semantic = _semantic_carrier(values, signs)
    cosine = math.cos(anchor_yaw)
    sine = math.sin(anchor_yaw)
    rotated = (
        cosine * semantic[0] + sine * semantic[1],
        -sine * semantic[0] + cosine * semantic[1],
        semantic[2],
    )
    return _joint_carrier(rotated, signs)


def _carrier_anchor_yaw(
    spec: CompiledProjectionSpec,
    captured_carrier: tuple[float, ...],
) -> float:
    return (
        spec.carrier_axis_signs[2] * captured_carrier[2]
        - spec.carrier_axis_signs[2] * spec.carrier_neutral_positions[2]
    )


def _restore_position_rows(
    spec: CompiledProjectionSpec,
    trajectory: SolverJointTrajectory,
    context: ProjectionContext,
    solver_positions: tuple[tuple[float, ...], ...],
) -> tuple[tuple[float, ...], ...]:
    physical_index = {
        joint_id: index for index, joint_id in enumerate(spec.physical_joint_layout)
    }
    solver_index = {
        joint_id: index for index, joint_id in enumerate(spec.solver_joint_layout)
    }
    carrier_set = set(spec.carrier_joint_ids)
    captured = dict(
        zip(spec.physical_joint_layout, context.captured_physical_position, strict=False)
    )
    if (
        spec.kind is ProjectionKind.PLANAR_SE2
        and spec.definition.carrier_mode is CarrierMode.PLANNED
    ):
        carrier_solver_indices = tuple(
            solver_index[joint_id] for joint_id in spec.carrier_joint_ids
        )
        carrier_anchor = _se2_compose(
            _semantic_carrier(
                context.captured_carrier_position,  # type: ignore[arg-type]
                spec.carrier_axis_signs,  # type: ignore[arg-type]
            ),
            _se2_inverse(
                _semantic_carrier(
                    spec.carrier_neutral_positions,  # type: ignore[arg-type]
                    spec.carrier_axis_signs,  # type: ignore[arg-type]
                )
            ),
        )
    else:
        carrier_solver_indices = ()
        carrier_anchor = (0.0, 0.0, 0.0)
    restored: list[tuple[float, ...]] = []
    for solver_row in solver_positions:
        physical_row = [captured[joint_id] for joint_id in spec.physical_joint_layout]
        for joint_id, index in solver_index.items():
            if joint_id not in carrier_set:
                physical_row[physical_index[joint_id]] = solver_row[index]
        if (
            spec.kind is ProjectionKind.PLANAR_SE2
            and spec.definition.carrier_mode is CarrierMode.PLANNED
        ):
            solver_carrier = tuple(
                solver_row[index] for index in carrier_solver_indices
            )
            physical_carrier = _joint_carrier(
                _se2_compose(
                    carrier_anchor,
                    _semantic_carrier(
                        solver_carrier,  # type: ignore[arg-type]
                        spec.carrier_axis_signs,  # type: ignore[arg-type]
                    ),
                ),
                spec.carrier_axis_signs,  # type: ignore[arg-type]
            )
            for joint_id, value in zip(spec.carrier_joint_ids, physical_carrier, strict=False):
                physical_row[physical_index[joint_id]] = value
        restored.append(tuple(physical_row))
    return tuple(restored)


def _restore_derivative_rows(
    spec: CompiledProjectionSpec,
    rows: TrajectoryRows | None,
    context: ProjectionContext,
) -> TrajectoryRows | None:
    if rows is None:
        return None
    physical_index = {
        joint_id: index for index, joint_id in enumerate(spec.physical_joint_layout)
    }
    solver_index = {
        joint_id: index for index, joint_id in enumerate(spec.solver_joint_layout)
    }
    carrier_set = set(spec.carrier_joint_ids)
    if (
        spec.kind is ProjectionKind.PLANAR_SE2
        and spec.definition.carrier_mode is CarrierMode.PLANNED
    ):
        carrier_solver_indices = tuple(
            solver_index[joint_id] for joint_id in spec.carrier_joint_ids
        )
        carrier_anchor = _se2_compose(
            _semantic_carrier(
                context.captured_carrier_position,  # type: ignore[arg-type]
                spec.carrier_axis_signs,  # type: ignore[arg-type]
            ),
            _se2_inverse(
                _semantic_carrier(
                    spec.carrier_neutral_positions,  # type: ignore[arg-type]
                    spec.carrier_axis_signs,  # type: ignore[arg-type]
                )
            ),
        )
    else:
        carrier_solver_indices = ()
        carrier_anchor = (0.0, 0.0, 0.0)
    restored: list[tuple[float, ...]] = []
    for solver_row in rows:
        physical_row = [0.0 for _joint_id in spec.physical_joint_layout]
        for joint_id, index in solver_index.items():
            if joint_id not in carrier_set:
                physical_row[physical_index[joint_id]] = solver_row[index]
        if carrier_solver_indices:
            solver_carrier = tuple(
                solver_row[index] for index in carrier_solver_indices
            )
            physical_carrier = _rotate_carrier_derivative(
                solver_carrier,  # type: ignore[arg-type]
                spec.carrier_axis_signs,  # type: ignore[arg-type]
                carrier_anchor[2],
            )
            for joint_id, value in zip(spec.carrier_joint_ids, physical_carrier, strict=False):
                physical_row[physical_index[joint_id]] = value
        restored.append(tuple(physical_row))
    return tuple(restored)


def _trajectory_within_limits(
    spec: CompiledProjectionSpec,
    position: TrajectoryRows,
    velocity: TrajectoryRows | None,
    acceleration: TrajectoryRows | None,
    jerk: TrajectoryRows | None,
    dt: float | None,
) -> bool:
    model_by_joint = {
        joint.joint_id: joint
        for joint in spec.physical_model.joints
        if joint.kind is not PhysicalJointKind.FIXED
    }
    for column, joint_id in enumerate(spec.physical_joint_layout):
        joint = model_by_joint[joint_id]
        limits = joint.limits
        if limits is None:
            return False
        if (
            joint.periodicity.range is PhysicalJointRange.BOUNDED
            and (
                limits.lower_position is None
                or limits.upper_position is None
                or any(
                    row[column] < limits.lower_position - _FLOAT_TOLERANCE
                    or row[column] > limits.upper_position + _FLOAT_TOLERANCE
                    for row in position
                )
            )
        ):
            return False
        for rows, limit in (
            (velocity, limits.max_velocity),
            (acceleration, limits.max_acceleration),
            (jerk, limits.max_jerk),
        ):
            if rows is not None and limit is not None and any(
                abs(row[column]) > limit + _FLOAT_TOLERANCE for row in rows
            ):
                return False
        if dt is not None and limits.max_velocity is not None and any(
            abs(second[column] - first[column])
            > limits.max_velocity * dt + _FLOAT_TOLERANCE
            for first, second in itertools.pairwise(position)
        ):
            return False
    return True


def restore_trajectory(
    spec: object,
    trajectory: object,
    context: object,
    *,
    capabilities: ProjectionCapabilities | None = None,
    periodic_turns: object = (),
) -> Result[PhysicalJointTrajectory, ProjectionError]:
    """Restore solver output to the exact physical model and request basis."""

    capabilities = ProjectionCapabilities() if capabilities is None else capabilities
    spec_result = _validated_spec(spec, "restore_trajectory")
    match spec_result:
        case Err(error):
            return Err(error)
        case Ok(compiled):
            pass
    context_result = _validated_context(context, compiled)
    match context_result:
        case Err(error):
            return Err(error)
        case Ok(valid_context):
            pass
    if not _valid_projection_capabilities(capabilities):
        return _error(
            ProjectionErrorCode.INVALID_CAPABILITIES,
            "every projection capability must be an explicit boolean",
            "restore_trajectory",
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
        )
    if (
        compiled.definition.carrier_mode is CarrierMode.PLANNED
        and not capabilities.planned_carrier_execution
    ):
        return _error(
            ProjectionErrorCode.PLANNED_EXECUTION_UNSUPPORTED,
            "planned carrier restore requires atomic carrier execution capability",
            "restore_trajectory",
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
        )
    trajectory_result = _validated_trajectory(trajectory, valid_context)
    match trajectory_result:
        case Err(error):
            return Err(error)
        case Ok(valid_trajectory):
            pass
    if (
        compiled.definition.carrier_mode is CarrierMode.FROZEN
        and not _frozen_carrier_unchanged(compiled, valid_trajectory)
    ):
        return _error(
            ProjectionErrorCode.FROZEN_CARRIER_MOVED,
            "solver trajectory moved a carrier coordinate locked at neutral",
            "restore_trajectory",
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
        )
    turn_result = _turn_intent(periodic_turns, compiled.yaw_joint_id)
    match turn_result:
        case Err(error):
            return Err(error)
        case Ok(turn_count):
            pass
    solver_positions = valid_trajectory.position
    if (
        compiled.kind is ProjectionKind.PLANAR_SE2
        and compiled.definition.carrier_mode is CarrierMode.PLANNED
        and compiled.yaw_joint_id is not None
        and compiled.yaw_period is not None
    ):
        yaw_index = compiled.solver_joint_layout.index(compiled.yaw_joint_id)
        yaw_neutral = compiled.carrier_neutral_positions[2]
        solver_positions = _unwrap_periodic_rows(
            valid_trajectory,
            yaw_index,
            yaw_neutral,
            compiled.yaw_period,
        )
        winding_path = tuple(
            round(
                    (
                        row[yaw_index]
                        - yaw_neutral
                        - _principal_periodic_delta(
                            row[yaw_index] - yaw_neutral,
                            compiled.yaw_period,
                        )
                    )
                    / compiled.yaw_period
                )
            for row in solver_positions
        )
        final_turns = winding_path[-1]
        if turn_count > 0:
            winding_matches = all(
                0 <= winding <= turn_count for winding in winding_path
            ) and all(
                current <= following
                for current, following in itertools.pairwise(winding_path)
            )
        elif turn_count < 0:
            winding_matches = all(
                turn_count <= winding <= 0 for winding in winding_path
            ) and all(
                current >= following
                for current, following in itertools.pairwise(winding_path)
            )
        else:
            winding_matches = all(winding == 0 for winding in winding_path)
        if final_turns != turn_count or not winding_matches:
            return _error(
                ProjectionErrorCode.IMPLICIT_FULL_TURN,
                "periodic waypoint winding must be monotonic in the explicit direction",
                "restore_trajectory",
                request_id=valid_context.request_id,
                robot_instance_id=valid_context.robot_instance_id,
            )
    elif turn_count != 0:
        return _error(
            ProjectionErrorCode.IMPLICIT_FULL_TURN,
            "frozen or identity projection cannot execute a carrier turn intent",
            "restore_trajectory",
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
        )
    restored_position = _restore_position_rows(
        compiled,
        valid_trajectory,
        valid_context,
        solver_positions,
    )
    restored_velocity = _restore_derivative_rows(
        compiled,
        valid_trajectory.velocity,
        valid_context,
    )
    restored_acceleration = _restore_derivative_rows(
        compiled,
        valid_trajectory.acceleration,
        valid_context,
    )
    restored_jerk = _restore_derivative_rows(
        compiled,
        valid_trajectory.jerk,
        valid_context,
    )
    if not _trajectory_within_limits(
        compiled,
        restored_position,
        restored_velocity,
        restored_acceleration,
        restored_jerk,
        valid_trajectory.dt,
    ):
        return _error(
            ProjectionErrorCode.TRAJECTORY_LIMIT_EXCEEDED,
            "restored trajectory exceeds physical position or derivative limits",
            "restore_trajectory",
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
        )
    return Ok(
        PhysicalJointTrajectory(
            request_id=valid_context.request_id,
            robot_instance_id=valid_context.robot_instance_id,
            model_token=valid_context.model_token,
            observation_id=valid_context.observation_id,
            generation=valid_context.generation,
            world_revision=valid_context.world_revision,
            simulation_epoch=valid_context.simulation_epoch,
            timestamp_s=valid_context.timestamp_s,
            controller_epoch=valid_context.controller_epoch,
            spec_digest=valid_context.spec_digest,
            solver_input_digest=valid_context.solver_input_digest,
            restore_context_digest=valid_context.restore_context_digest,
            native_root_world_pose=valid_context.native_root_world_pose,
            joint_names=compiled.physical_joint_layout,
            position=restored_position,
            velocity=restored_velocity,
            acceleration=restored_acceleration,
            jerk=restored_jerk,
            dt=valid_trajectory.dt,
        )
    )


__all__ = [
    "CarrierMode",
    "CompiledProjectionSpec",
    "PeriodicJointLift",
    "PeriodicTurnIntent",
    "PhysicalJointTrajectory",
    "PlanningJointState",
    "ProjectedPlanningState",
    "ProjectionCapabilities",
    "ProjectionContext",
    "ProjectionDefinition",
    "ProjectionEnvelope",
    "ProjectionError",
    "ProjectionErrorCode",
    "ProjectionKind",
    "SolverJointTrajectory",
    "compile_projection",
    "project_robot_state",
    "restore_trajectory",
]
