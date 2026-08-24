"""Immutable physical robot kinematics values published by simulator adapters."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.task.ports.models import StateRevision
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.core.models import Pose, Transform


class PhysicalJointKind(StrEnum):
    """Supported scalar physical joint topology kinds."""

    FIXED = "fixed"
    REVOLUTE = "revolute"
    PRISMATIC = "prismatic"


class PhysicalJointRange(StrEnum):
    """Whether a scalar joint coordinate has positional bounds."""

    BOUNDED = "bounded"
    CONTINUOUS = "continuous"


class PhysicalJointPositionReporting(StrEnum):
    """How a simulator publishes a continuous joint coordinate."""

    WRAPPED = "wrapped"
    UNBOUNDED = "unbounded"


@dataclass(frozen=True, slots=True)
class PhysicalModelToken:
    """Stable identity and content digest for one physical robot model."""

    model_id: str
    revision: StateRevision
    sha256: str


@dataclass(frozen=True, slots=True)
class PhysicalJointPeriodicity:
    """Physical coordinate range, period, and publication representation."""

    range: PhysicalJointRange
    period: float | None
    reported_as: PhysicalJointPositionReporting


@dataclass(frozen=True, slots=True)
class PhysicalJointLimits:
    """Physical scalar-joint limits in SI units when the simulator knows them."""

    lower_position: float | None
    upper_position: float | None
    max_velocity: float | None = None
    max_acceleration: float | None = None
    max_jerk: float | None = None


@dataclass(frozen=True, slots=True)
class PhysicalJointModel:
    """One stable scalar joint and its physical place in the link tree."""

    joint_id: str
    parent_link: str
    child_link: str
    kind: PhysicalJointKind
    axis: tuple[float, float, float] | None
    parent_from_joint: Transform
    limits: PhysicalJointLimits | None
    neutral_position: float
    periodicity: PhysicalJointPeriodicity


@dataclass(frozen=True, slots=True)
class PhysicalRobotModel:
    """Complete immutable physical link tree for one model token."""

    token: PhysicalModelToken
    native_root_link: str
    links: tuple[str, ...]
    joints: tuple[PhysicalJointModel, ...]


@dataclass(frozen=True, slots=True)
class PhysicalJointState:
    """One observed movable joint coordinate in SI units."""

    joint_id: str
    position: float
    velocity: float | None = None
    acceleration: float | None = None


@dataclass(frozen=True, slots=True)
class PhysicalLinkPose:
    """Requested physical link pose expressed in the snapshot world frame."""

    link_id: str
    world_pose: Pose


@dataclass(frozen=True, slots=True)
class PhysicalRobotState:
    """Complete movable-joint state for one physical robot at one revision."""

    robot_instance_id: str
    model_token: PhysicalModelToken
    state_revision: StateRevision
    controller_epoch: StateRevision
    native_root_world_pose: Pose
    joints: tuple[PhysicalJointState, ...]
    link_world_poses: tuple[PhysicalLinkPose, ...] = ()


@dataclass(frozen=True, slots=True)
class PhysicalRobotSnapshot:
    """Robot states atomically published on one Observation basis."""

    observation_id: int | str
    generation: int
    world_revision: StateRevision
    simulation_epoch: StateRevision
    timestamp_s: float
    robots: tuple[PhysicalRobotState, ...]


class PhysicalKinematicsErrorCode(StrEnum):
    INVALID_MODEL_TOKEN = "invalid_model_token"
    INVALID_MODEL = "invalid_model"
    INVALID_JOINT = "invalid_joint"
    INVALID_PERIODICITY = "invalid_periodicity"
    INVALID_LIMITS = "invalid_limits"
    INVALID_TOPOLOGY = "invalid_topology"
    INVALID_STATE = "invalid_state"
    MODEL_MISMATCH = "model_mismatch"
    REVISION_MISMATCH = "revision_mismatch"
    INVALID_SNAPSHOT = "invalid_snapshot"


@dataclass(frozen=True, slots=True)
class PhysicalKinematicsError:
    """Path-aware rejection of an invalid physical model or atomic state."""

    code: PhysicalKinematicsErrorCode
    message: str
    path: str
    model_id: str | None = None
    robot_instance_id: str | None = None
    state_revision: StateRevision | None = None


def _error(
    code: PhysicalKinematicsErrorCode,
    message: str,
    path: str,
    *,
    model_id: str | None = None,
    robot_instance_id: str | None = None,
    state_revision: StateRevision | None = None,
) -> Err[PhysicalKinematicsError]:
    return Err(
        PhysicalKinematicsError(
            code=code,
            message=message,
            path=path,
            model_id=model_id,
            robot_instance_id=robot_instance_id,
            state_revision=state_revision,
        )
    )


def _valid_identity(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        return False
    if isinstance(value, int):
        return value >= 0
    return bool(value.strip())


def _valid_revision(value: object) -> bool:
    return _valid_identity(value)


def _valid_name(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _valid_sha256(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


def _finite_number(value: object) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )


def _finite_optional(value: object) -> bool:
    return value is None or _finite_number(value)


def validate_physical_model_token(
    value: object,
    *,
    path: str = "model.token",
) -> Result[PhysicalModelToken, PhysicalKinematicsError]:
    """Validate a physical model token without normalizing its identity."""

    if not isinstance(value, PhysicalModelToken):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL_TOKEN,
            "physical model token must be a PhysicalModelToken",
            path,
        )
    if (
        not _valid_name(value.model_id)
        or not _valid_revision(value.revision)
        or not _valid_sha256(value.sha256)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL_TOKEN,
            "physical model token requires a model id, revision, and lowercase sha256",
            path,
            model_id=value.model_id if isinstance(value.model_id, str) else None,
        )
    return Ok(value)


def _validate_periodicity(
    value: object,
    *,
    joint_kind: PhysicalJointKind,
    path: str,
    model_id: str,
) -> Result[PhysicalJointPeriodicity, PhysicalKinematicsError]:
    if (
        not isinstance(value, PhysicalJointPeriodicity)
        or not isinstance(value.range, PhysicalJointRange)
        or not isinstance(value.reported_as, PhysicalJointPositionReporting)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_PERIODICITY,
            "joint periodicity must use typed range and reporting values",
            path,
            model_id=model_id,
        )
    period = value.period
    if value.range is PhysicalJointRange.CONTINUOUS:
        if (
            joint_kind is not PhysicalJointKind.REVOLUTE
            or period is None
            or not _finite_number(period)
            or not math.isclose(period, math.tau, rel_tol=0.0, abs_tol=1e-9)
        ):
            return _error(
                PhysicalKinematicsErrorCode.INVALID_PERIODICITY,
                "continuous revolute joints must use the SI-radian period tau",
                path,
                model_id=model_id,
            )
    elif (
        period is not None
        or value.reported_as is not PhysicalJointPositionReporting.UNBOUNDED
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_PERIODICITY,
            "bounded joints must not declare a period or wrapped reporting",
            path,
            model_id=model_id,
        )
    return Ok(value)


def _validate_limits(
    value: object,
    *,
    joint_kind: PhysicalJointKind,
    periodicity: PhysicalJointPeriodicity,
    neutral_position: float,
    path: str,
    model_id: str,
) -> Result[PhysicalJointLimits | None, PhysicalKinematicsError]:
    if joint_kind is PhysicalJointKind.FIXED:
        if value is not None:
            return _error(
                PhysicalKinematicsErrorCode.INVALID_LIMITS,
                "fixed joints must not declare scalar limits",
                path,
                model_id=model_id,
            )
        return Ok(None)
    if not isinstance(value, PhysicalJointLimits):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_LIMITS,
            "movable joints require typed physical limits",
            path,
            model_id=model_id,
        )
    lower = value.lower_position
    upper = value.upper_position
    if (
        not _finite_optional(lower)
        or not _finite_optional(upper)
        or (lower is None) != (upper is None)
        or (lower is not None and upper is not None and lower > upper)
        or any(
            not _finite_optional(limit)
            or (limit is not None and limit <= 0.0)
            for limit in (value.max_velocity, value.max_acceleration, value.max_jerk)
        )
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_LIMITS,
            "joint limits must be finite, ordered, paired, and positive where bounded",
            path,
            model_id=model_id,
        )
    if periodicity.range is PhysicalJointRange.CONTINUOUS:
        if lower is not None or upper is not None:
            return _error(
                PhysicalKinematicsErrorCode.INVALID_LIMITS,
                "continuous joints must not declare position limits",
                path,
                model_id=model_id,
            )
    elif lower is None or upper is None:
        return _error(
            PhysicalKinematicsErrorCode.INVALID_LIMITS,
            "bounded movable joints require lower and upper position limits",
            path,
            model_id=model_id,
        )
    elif neutral_position < lower or neutral_position > upper:
        return _error(
            PhysicalKinematicsErrorCode.INVALID_LIMITS,
            "joint neutral position must lie within its position limits",
            path,
            model_id=model_id,
        )
    return Ok(value)


def _validate_joint(
    value: object,
    *,
    links: frozenset[str],
    index: int,
    model_id: str,
) -> Result[PhysicalJointModel, PhysicalKinematicsError]:
    path = f"model.joints[{index}]"
    if not isinstance(value, PhysicalJointModel):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_JOINT,
            "model joints must contain PhysicalJointModel values",
            path,
            model_id=model_id,
        )
    if (
        not _valid_name(value.joint_id)
        or not _valid_name(value.parent_link)
        or not _valid_name(value.child_link)
        or value.parent_link not in links
        or value.child_link not in links
        or value.parent_link == value.child_link
        or not isinstance(value.kind, PhysicalJointKind)
        or not isinstance(value.parent_from_joint, Transform)
        or not _finite_number(value.neutral_position)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_JOINT,
            "joint identity, topology, transform, kind, and neutral position must be valid",
            path,
            model_id=model_id,
        )
    if value.kind is PhysicalJointKind.FIXED:
        if value.axis is not None or value.neutral_position != 0.0:
            return _error(
                PhysicalKinematicsErrorCode.INVALID_JOINT,
                "fixed joints require no axis and a zero neutral position",
                path,
                model_id=model_id,
            )
    elif (
        not isinstance(value.axis, tuple)
        or len(value.axis) != 3
        or any(not _finite_number(component) for component in value.axis)
        or not math.isclose(
            sum(component * component for component in value.axis),
            1.0,
            rel_tol=1e-9,
            abs_tol=1e-9,
        )
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_JOINT,
            "movable joint axes must be finite unit three-vectors",
            f"{path}.axis",
            model_id=model_id,
        )
    periodicity_result = _validate_periodicity(
        value.periodicity,
        joint_kind=value.kind,
        path=f"{path}.periodicity",
        model_id=model_id,
    )
    match periodicity_result:
        case Err(error):
            return Err(error)
        case Ok(periodicity):
            limits_result = _validate_limits(
                value.limits,
                joint_kind=value.kind,
                periodicity=periodicity,
                neutral_position=value.neutral_position,
                path=f"{path}.limits",
                model_id=model_id,
            )
    match limits_result:
        case Err(error):
            return Err(error)
        case Ok():
            return Ok(value)


def _validate_tree(
    model: PhysicalRobotModel,
    *,
    model_id: str,
) -> Result[None, PhysicalKinematicsError]:
    joint_ids = tuple(joint.joint_id for joint in model.joints)
    child_links = tuple(joint.child_link for joint in model.joints)
    if len(joint_ids) != len(set(joint_ids)):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
            "physical joint ids must be unique",
            "model.joints",
            model_id=model_id,
        )
    if len(child_links) != len(set(child_links)):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
            "every non-root link must have exactly one parent joint",
            "model.joints",
            model_id=model_id,
        )
    if model.native_root_link in child_links:
        return _error(
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
            "native root link must not have a parent joint",
            "model.native_root_link",
            model_id=model_id,
        )
    expected_children = set(model.links) - {model.native_root_link}
    if set(child_links) != expected_children:
        return _error(
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
            "every non-root link must appear exactly once as a joint child",
            "model.joints",
            model_id=model_id,
        )
    reachable = {model.native_root_link}
    previous_size = -1
    while len(reachable) != previous_size:
        previous_size = len(reachable)
        reachable.update(
            joint.child_link
            for joint in model.joints
            if joint.parent_link in reachable
        )
    if reachable != set(model.links):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
            "physical link topology must be one tree rooted at native_root_link",
            "model.joints",
            model_id=model_id,
        )
    return Ok(None)


def validate_physical_robot_model(
    value: object,
) -> Result[PhysicalRobotModel, PhysicalKinematicsError]:
    """Validate a complete scalar-joint physical link tree."""

    if not isinstance(value, PhysicalRobotModel):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL,
            "physical robot model must be a PhysicalRobotModel",
            "model",
        )
    token_result = validate_physical_model_token(value.token)
    match token_result:
        case Err(error):
            return Err(error)
        case Ok(token):
            model_id = token.model_id
    if (
        not _valid_name(value.native_root_link)
        or not isinstance(value.links, tuple)
        or not value.links
        or any(not _valid_name(link) for link in value.links)
        or len(value.links) != len(set(value.links))
        or value.native_root_link not in value.links
        or not isinstance(value.joints, tuple)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL,
            "model requires a unique link tuple containing its native root and a joint tuple",
            "model",
            model_id=model_id,
        )
    links = frozenset(value.links)
    for index, joint in enumerate(value.joints):
        joint_result = _validate_joint(
            joint,
            links=links,
            index=index,
            model_id=model_id,
        )
        match joint_result:
            case Err(error):
                return Err(error)
            case Ok():
                pass
    tree_result = _validate_tree(value, model_id=model_id)
    match tree_result:
        case Err(error):
            return Err(error)
        case Ok():
            return Ok(value)


def _validate_joint_state(
    value: object,
    *,
    index: int,
    model_id: str,
    robot_instance_id: str,
    state_revision: StateRevision,
) -> Result[PhysicalJointState, PhysicalKinematicsError]:
    path = f"state.joints[{index}]"
    if (
        not isinstance(value, PhysicalJointState)
        or not _valid_name(value.joint_id)
        or not _finite_number(value.position)
        or not _finite_optional(value.velocity)
        or not _finite_optional(value.acceleration)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "joint state requires an id and finite position, velocity, and acceleration",
            path,
            model_id=model_id,
            robot_instance_id=robot_instance_id,
            state_revision=state_revision,
        )
    return Ok(value)


def _validate_link_pose(
    value: object,
    *,
    links: frozenset[str],
    world_frame: object,
    index: int,
    model_id: str,
    robot_instance_id: str,
    state_revision: StateRevision,
) -> Result[PhysicalLinkPose, PhysicalKinematicsError]:
    path = f"state.link_world_poses[{index}]"
    if (
        not isinstance(value, PhysicalLinkPose)
        or not _valid_name(value.link_id)
        or value.link_id not in links
        or not isinstance(value.world_pose, Pose)
        or value.world_pose.frame_id != world_frame
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "link pose must identify a model link in the native-root world frame",
            path,
            model_id=model_id,
            robot_instance_id=robot_instance_id,
            state_revision=state_revision,
        )
    return Ok(value)


def _validate_state_against_model(
    value: PhysicalRobotState,
    model: PhysicalRobotModel,
) -> Result[PhysicalRobotState, PhysicalKinematicsError]:
    model_id = model.token.model_id
    robot_id = value.robot_instance_id
    revision = value.state_revision
    if value.model_token != model.token:
        return _error(
            PhysicalKinematicsErrorCode.MODEL_MISMATCH,
            "physical robot state model token does not match its model",
            "state.model_token",
            model_id=model_id,
            robot_instance_id=robot_id,
            state_revision=revision if _valid_revision(revision) else None,
        )
    if (
        not _valid_name(robot_id)
        or not _valid_revision(revision)
        or not _valid_revision(value.controller_epoch)
        or not isinstance(value.native_root_world_pose, Pose)
        or not isinstance(value.joints, tuple)
        or not isinstance(value.link_world_poses, tuple)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "physical robot state requires identity, revisions, root pose, and tuple state",
            "state",
            model_id=model_id,
            robot_instance_id=robot_id if isinstance(robot_id, str) else None,
            state_revision=revision if _valid_revision(revision) else None,
        )
    for index, joint in enumerate(value.joints):
        joint_result = _validate_joint_state(
            joint,
            index=index,
            model_id=model_id,
            robot_instance_id=robot_id,
            state_revision=revision,
        )
        match joint_result:
            case Err(error):
                return Err(error)
            case Ok():
                pass
    joint_ids = tuple(joint.joint_id for joint in value.joints)
    expected_joint_ids = {
        joint.joint_id
        for joint in model.joints
        if joint.kind is not PhysicalJointKind.FIXED
    }
    if len(joint_ids) != len(set(joint_ids)) or set(joint_ids) != expected_joint_ids:
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "joint state must contain every movable model joint exactly once",
            "state.joints",
            model_id=model_id,
            robot_instance_id=robot_id,
            state_revision=revision,
        )
    links = frozenset(model.links)
    for index, link_pose in enumerate(value.link_world_poses):
        pose_result = _validate_link_pose(
            link_pose,
            links=links,
            world_frame=value.native_root_world_pose.frame_id,
            index=index,
            model_id=model_id,
            robot_instance_id=robot_id,
            state_revision=revision,
        )
        match pose_result:
            case Err(error):
                return Err(error)
            case Ok():
                pass
    link_ids = tuple(link_pose.link_id for link_pose in value.link_world_poses)
    if len(link_ids) != len(set(link_ids)):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "requested link world poses must have unique link ids",
            "state.link_world_poses",
            model_id=model_id,
            robot_instance_id=robot_id,
            state_revision=revision,
        )
    return Ok(value)


def validate_physical_robot_state(
    value: object,
    model: object,
) -> Result[PhysicalRobotState, PhysicalKinematicsError]:
    """Validate exact physical state against one immutable model token."""

    model_result = validate_physical_robot_model(model)
    match model_result:
        case Err(error):
            return Err(error)
        case Ok(valid_model):
            pass
    if not isinstance(value, PhysicalRobotState):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_STATE,
            "physical robot state must be a PhysicalRobotState",
            "state",
            model_id=valid_model.token.model_id,
        )
    return _validate_state_against_model(value, valid_model)


def validate_physical_robot_snapshot(
    value: object,
    models: object,
) -> Result[PhysicalRobotSnapshot, PhysicalKinematicsError]:
    """Validate one complete atomic robot publication against immutable models."""

    if (
        not isinstance(models, tuple)
        or not models
        or any(not isinstance(model, PhysicalRobotModel) for model in models)
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL,
            "snapshot validation requires a non-empty tuple of physical models",
            "models",
        )
    valid_models: list[PhysicalRobotModel] = []
    for model in models:
        model_result = validate_physical_robot_model(model)
        match model_result:
            case Err(error):
                return Err(error)
            case Ok(valid_model):
                valid_models.append(valid_model)
    model_tokens = tuple(model.token for model in valid_models)
    model_ids = tuple(model.token.model_id for model in valid_models)
    if len(model_tokens) != len(set(model_tokens)) or len(model_ids) != len(set(model_ids)):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_MODEL,
            "snapshot model tokens and model ids must be unique",
            "models",
        )
    if not isinstance(value, PhysicalRobotSnapshot):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_SNAPSHOT,
            "physical robot snapshot must be a PhysicalRobotSnapshot",
            "snapshot",
        )
    if (
        not _valid_identity(value.observation_id)
        or isinstance(value.generation, bool)
        or not isinstance(value.generation, int)
        or value.generation < 0
        or not _valid_revision(value.world_revision)
        or not _valid_revision(value.simulation_epoch)
        or not _finite_number(value.timestamp_s)
        or value.timestamp_s < 0.0
        or not isinstance(value.robots, tuple)
        or not value.robots
    ):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_SNAPSHOT,
            "snapshot requires one valid atomic basis and a non-empty robot tuple",
            "snapshot",
            state_revision=(
                value.world_revision if _valid_revision(value.world_revision) else None
            ),
        )
    model_by_token = {model.token: model for model in valid_models}
    robot_ids: list[str] = []
    world_frame: object | None = None
    for index, state in enumerate(value.robots):
        if not isinstance(state, PhysicalRobotState):
            return _error(
                PhysicalKinematicsErrorCode.INVALID_STATE,
                "snapshot robots must contain PhysicalRobotState values",
                f"snapshot.robots[{index}]",
                state_revision=value.world_revision,
            )
        model = model_by_token.get(state.model_token)
        if model is None:
            return _error(
                PhysicalKinematicsErrorCode.MODEL_MISMATCH,
                "snapshot robot state references an unknown physical model token",
                f"snapshot.robots[{index}].model_token",
                model_id=state.model_token.model_id,
                robot_instance_id=state.robot_instance_id,
                state_revision=value.world_revision,
            )
        state_result = _validate_state_against_model(state, model)
        match state_result:
            case Err(error):
                return Err(error)
            case Ok(valid_state):
                pass
        if valid_state.state_revision != value.world_revision:
            return _error(
                PhysicalKinematicsErrorCode.REVISION_MISMATCH,
                "every robot state revision must equal the snapshot world revision",
                f"snapshot.robots[{index}].state_revision",
                model_id=model.token.model_id,
                robot_instance_id=valid_state.robot_instance_id,
                state_revision=valid_state.state_revision,
            )
        if world_frame is None:
            world_frame = valid_state.native_root_world_pose.frame_id
        elif valid_state.native_root_world_pose.frame_id != world_frame:
            return _error(
                PhysicalKinematicsErrorCode.INVALID_SNAPSHOT,
                "every robot state in an atomic snapshot must share one world frame",
                f"snapshot.robots[{index}].native_root_world_pose",
                model_id=model.token.model_id,
                robot_instance_id=valid_state.robot_instance_id,
                state_revision=valid_state.state_revision,
            )
        robot_ids.append(valid_state.robot_instance_id)
    if len(robot_ids) != len(set(robot_ids)):
        return _error(
            PhysicalKinematicsErrorCode.INVALID_SNAPSHOT,
            "physical robot instance ids must be unique within a snapshot",
            "snapshot.robots",
            state_revision=value.world_revision,
        )
    return Ok(value)


__all__ = [
    "PhysicalJointKind",
    "PhysicalJointLimits",
    "PhysicalJointModel",
    "PhysicalJointPeriodicity",
    "PhysicalJointPositionReporting",
    "PhysicalJointRange",
    "PhysicalJointState",
    "PhysicalKinematicsError",
    "PhysicalKinematicsErrorCode",
    "PhysicalLinkPose",
    "PhysicalModelToken",
    "PhysicalRobotModel",
    "PhysicalRobotSnapshot",
    "PhysicalRobotState",
    "validate_physical_model_token",
    "validate_physical_robot_model",
    "validate_physical_robot_snapshot",
    "validate_physical_robot_state",
]
