"""Deterministic forward kinematics and damped-least-squares inverse kinematics."""

from __future__ import annotations

import hashlib
import math
import random
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import TypedDict

import numpy as np
from fastsim_kinematics_solver_spi import (
    IKFailureCode,
    IKRequest,
    IKSolution,
    IKSolveResponse,
    JointState,
    JointType,
    KinematicsContractError,
    KinematicsModel,
    KinematicsModelError,
    KinematicsSolverDescriptor,
    Pose,
    SolveCancellation,
    SolveStatus,
)

from ._descriptor import (
    PORTABLE_ALGORITHM,
    PORTABLE_SOLVER_ID,
    PORTABLE_SOLVER_VERSION,
    portable_solver_descriptor,
)
from .math3d import (
    FloatArray,
    identity_transform,
    matrix_to_quat_xyzw,
    orientation_residual_xyzw,
    origin_transform,
    prismatic_transform,
    revolute_transform,
)
from .urdf import SerialChain, UrdfJoint, parse_urdf

_DISTRIBUTION = "fastsim-kinematics-solver-portable"


@dataclass(frozen=True, slots=True)
class _SolverConfig:
    damping: float
    position_weight: float
    orientation_weight: float
    max_angular_step_rad: float
    max_linear_step_m: float


@dataclass(frozen=True, slots=True)
class _Evaluation:
    transform: FloatArray
    joint_origins: tuple[FloatArray, ...]
    joint_axes: tuple[FloatArray, ...]


@dataclass(frozen=True, slots=True)
class _PreparationFailure:
    code: IKFailureCode
    message: str


class _ResponseIdentity(TypedDict):
    request_id: str
    run_id: str
    generation: int
    robot_entity_id: str
    base_frame_id: str
    tip_frame_id: str
    solver_id: str
    solver_version: str
    solver_distribution: str
    algorithm: str
    model_digest: str


class PortableKinematicsSolver:
    """A simulator-independent solver over any selected serial chain in one URDF tree."""

    __slots__ = ("_chains", "_clock", "_closed", "_config", "_model", "_model_digest", "_state_lock")

    def __init__(
        self,
        model: KinematicsModel,
        config: Mapping[str, object] | None = None,
        *,
        _clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not isinstance(model, KinematicsModel):
            raise TypeError("portable solver requires KinematicsModel")
        if model.format != "urdf":
            raise KinematicsModelError("portable solver currently supports model format 'urdf' only")
        self._config = _parse_config({} if config is None else config)
        self._model = parse_urdf(model.content)
        # Provenance is calculated once at model load; no hashing occurs in solve().
        self._model_digest = f"sha256:{hashlib.sha256(model.content.encode('utf-8')).hexdigest()}"
        self._chains: dict[tuple[str, str], SerialChain] = {}
        self._clock = _clock
        self._closed = False
        self._state_lock = threading.RLock()

    @classmethod
    def from_urdf(
        cls,
        content: str,
        *,
        model_id: str = "robot",
        source_uri: str | None = None,
        config: Mapping[str, object] | None = None,
    ) -> PortableKinematicsSolver:
        """Beginner convenience constructor that still uses the canonical model contract."""

        return cls(KinematicsModel(model_id=model_id, format="urdf", content=content, source_uri=source_uri), config)

    @property
    def descriptor(self) -> KinematicsSolverDescriptor:
        return portable_solver_descriptor()

    @property
    def model_digest(self) -> str:
        return self._model_digest

    def forward(self, *, base_frame_id: str, tip_frame_id: str, joints: JointState) -> Pose:
        self._ensure_open()
        chain = self._chain(base_frame_id, tip_frame_id)
        positions = self._validate_joint_state(chain, joints)
        evaluation = _evaluate(chain, positions)
        return _pose_from_transform(base_frame_id, evaluation.transform)

    def solve(self, request: IKRequest, cancellation: SolveCancellation | None = None) -> IKSolveResponse:
        self._ensure_open()
        if not isinstance(request, IKRequest):
            raise TypeError("portable solve requires IKRequest")
        started = self._clock()
        if request.collision_mode not in self.descriptor.collision_modes:
            return self._failure(
                request,
                SolveStatus.UNSUPPORTED,
                IKFailureCode.COLLISION_MODE_UNSUPPORTED,
                f"portable solver does not implement collision mode {request.collision_mode.value!r}",
                started=started,
            )
        if request.max_solutions != 1:
            return self._failure(
                request,
                SolveStatus.UNSUPPORTED,
                IKFailureCode.MULTIPLE_SOLUTIONS_UNSUPPORTED,
                "portable solver v1 returns exactly one deterministic solution",
                started=started,
            )
        if request.target.reference_frame_id != request.base_frame_id:
            return self._failure(
                request,
                SolveStatus.UNSUPPORTED,
                IKFailureCode.REFERENCE_FRAME_UNSUPPORTED,
                "portable target pose must be expressed in base_frame_id",
                started=started,
            )
        try:
            chain = self._chain(request.base_frame_id, request.tip_frame_id)
        except KinematicsModelError as error:
            return self._failure(
                request,
                SolveStatus.INVALID_REQUEST,
                IKFailureCode.REFERENCE_FRAME_UNSUPPORTED,
                str(error),
                started=started,
            )
        if _cancelled(cancellation):
            return self._failure(
                request,
                SolveStatus.CANCELLED,
                IKFailureCode.CANCELLED,
                "solve was cancelled before iteration",
                started=started,
            )
        if self._clock() - started >= request.timeout_s:
            return self._failure(
                request,
                SolveStatus.TIMEOUT,
                IKFailureCode.TIMEOUT,
                "solve deadline elapsed before iteration",
                started=started,
            )
        prepared = self._prepare_positions(chain, request)
        if isinstance(prepared, _PreparationFailure):
            return self._failure(
                request,
                SolveStatus.INVALID_REQUEST,
                prepared.code,
                prepared.message,
                started=started,
            )
        positions, locked_mask = prepared
        target_position = np.asarray(request.target.xyz_m, dtype=np.float64)
        if float(np.linalg.norm(target_position)) > chain.conservative_reach_m + request.position_tolerance_m:
            return self._failure(
                request,
                SolveStatus.NO_SOLUTION,
                IKFailureCode.TARGET_UNREACHABLE,
                "target position is outside the chain's conservative reach bound",
                started=started,
                diagnostics=(f"conservative_reach_m={chain.conservative_reach_m:.9g}",),
            )
        free_indices = tuple(index for index, locked in enumerate(locked_mask) if not locked)
        last_position_residual = math.inf
        last_orientation_residual = math.inf
        iterations = 0
        try:
            for iteration in range(request.max_iterations + 1):
                if _cancelled(cancellation):
                    return self._failure(
                        request,
                        SolveStatus.CANCELLED,
                        IKFailureCode.CANCELLED,
                        "solve was cancelled",
                        started=started,
                        iterations=iterations,
                    )
                if self._clock() - started >= request.timeout_s:
                    return self._failure(
                        request,
                        SolveStatus.TIMEOUT,
                        IKFailureCode.TIMEOUT,
                        "solve deadline elapsed",
                        started=started,
                        iterations=iterations,
                        diagnostics=_residual_diagnostics(last_position_residual, last_orientation_residual),
                    )
                evaluation = _evaluate(chain, positions)
                achieved_pose = _pose_from_transform(request.base_frame_id, evaluation.transform)
                position_error = target_position - evaluation.transform[:3, 3]
                orientation_error = orientation_residual_xyzw(request.target.quat_xyzw, achieved_pose.quat_xyzw)
                last_position_residual = math.hypot(*position_error)
                last_orientation_residual = math.hypot(*orientation_error)
                if (
                    last_position_residual <= request.position_tolerance_m
                    and last_orientation_residual <= request.orientation_tolerance_rad
                ):
                    if _cancelled(cancellation):
                        return self._failure(
                            request,
                            SolveStatus.CANCELLED,
                            IKFailureCode.CANCELLED,
                            "solve was cancelled before result publication",
                            started=started,
                            iterations=iterations,
                        )
                    if self._clock() - started >= request.timeout_s:
                        return self._failure(
                            request,
                            SolveStatus.TIMEOUT,
                            IKFailureCode.TIMEOUT,
                            "solve deadline elapsed before result publication",
                            started=started,
                            iterations=iterations,
                        )
                    solution = IKSolution(
                        joints=JointState(
                            chain.active_joint_ids,
                            tuple(float(value) for value in positions),
                            chain.active_joint_units,
                        ),
                        achieved_pose=achieved_pose,
                        position_residual_m=last_position_residual,
                        orientation_residual_rad=last_orientation_residual,
                    )
                    return IKSolveResponse(
                        **self._response_identity(request),
                        status=SolveStatus.SUCCESS,
                        solutions=(solution,),
                        iterations=iterations,
                        elapsed_s=max(0.0, self._clock() - started),
                        collision_mode=request.collision_mode,
                        collision_check_performed=False,
                        world_revision=None,
                        geometry_transform_revision=None,
                    )
                if iteration == request.max_iterations or not free_indices:
                    break
                jacobian = _jacobian(chain, evaluation)[:, free_indices]
                residual = np.concatenate((position_error, orientation_error))
                weights = np.asarray(
                    (self._config.position_weight,) * 3 + (self._config.orientation_weight,) * 3,
                    dtype=np.float64,
                )
                weighted_jacobian = weights[:, None] * jacobian
                weighted_error = weights * residual
                system = weighted_jacobian @ weighted_jacobian.T + (
                    self._config.damping * self._config.damping
                ) * np.eye(6, dtype=np.float64)
                delta_free = weighted_jacobian.T @ np.linalg.solve(system, weighted_error)
                delta = np.zeros_like(positions)
                for source_index, joint_index in enumerate(free_indices):
                    joint = chain.active_joints[joint_index]
                    limit = (
                        self._config.max_linear_step_m
                        if joint.joint_type is JointType.PRISMATIC
                        else self._config.max_angular_step_rad
                    )
                    delta[joint_index] = float(np.clip(delta_free[source_index], -limit, limit))
                positions = self._line_search(
                    chain,
                    positions,
                    delta,
                    locked_mask,
                    target_position,
                    request.target.quat_xyzw,
                    weights,
                )
                iterations += 1
        except (FloatingPointError, np.linalg.LinAlgError) as error:
            return self._failure(
                request,
                SolveStatus.PROVIDER_ERROR,
                IKFailureCode.PROVIDER_FAILURE,
                f"numerical solver failed: {type(error).__name__}",
                started=started,
                iterations=iterations,
            )
        at_limit = _any_at_limit(chain, positions, locked_mask)
        failure_code = IKFailureCode.JOINT_LIMITS_INFEASIBLE if at_limit else IKFailureCode.CONVERGENCE_FAILED
        message = (
            "target could not be reached within joint limits"
            if at_limit
            else "damped-least-squares iterations did not reach the requested tolerances"
        )
        return self._failure(
            request,
            SolveStatus.NO_SOLUTION,
            failure_code,
            message,
            started=started,
            iterations=iterations,
            diagnostics=_residual_diagnostics(last_position_residual, last_orientation_residual),
        )

    def close(self) -> None:
        with self._state_lock:
            self._closed = True
            self._chains.clear()

    def _chain(self, base_frame_id: str, tip_frame_id: str) -> SerialChain:
        with self._state_lock:
            self._ensure_open_unlocked()
            key = (base_frame_id, tip_frame_id)
            chain = self._chains.get(key)
            if chain is None:
                chain = self._model.select_chain(base_frame_id, tip_frame_id)
                self._chains[key] = chain
            return chain

    def _validate_joint_state(self, chain: SerialChain, state: JointState) -> FloatArray:
        if not isinstance(state, JointState):
            raise TypeError("forward kinematics requires JointState")
        if state.joint_ids != chain.active_joint_ids:
            raise KinematicsContractError("joint IDs and order must exactly match the selected URDF chain")
        if state.units != chain.active_joint_units:
            raise KinematicsContractError("joint units must exactly match the selected URDF chain")
        positions = np.asarray(state.positions, dtype=np.float64)
        for index, joint in enumerate(chain.active_joints):
            if not _within_limit(joint, float(positions[index])):
                raise KinematicsContractError(f"joint {joint.name!r} position is outside URDF limits")
        return positions

    def _prepare_positions(
        self, chain: SerialChain, request: IKRequest
    ) -> tuple[FloatArray, tuple[bool, ...]] | _PreparationFailure:
        active = chain.active_joints
        if request.start is not None:
            try:
                positions = self._validate_joint_state(chain, request.start)
            except KinematicsContractError as error:
                return _PreparationFailure(IKFailureCode.JOINT_STATE_MISMATCH, str(error))
        else:
            positions = _initial_positions(active, request.seed)
        locks_by_id = {lock.joint_id: lock for lock in request.locked_joints}
        unknown = tuple(sorted(set(locks_by_id) - set(chain.active_joint_ids)))
        if unknown:
            return _PreparationFailure(
                IKFailureCode.INVALID_LOCK,
                f"locked joint is not in selected chain: {unknown[0]!r}",
            )
        locked: list[bool] = []
        for index, joint in enumerate(active):
            lock = locks_by_id.get(joint.name)
            if lock is None:
                locked.append(False)
                continue
            if lock.unit != joint.unit:
                return _PreparationFailure(IKFailureCode.INVALID_LOCK, f"locked joint {joint.name!r} has wrong unit")
            if not _within_limit(joint, lock.position):
                return _PreparationFailure(
                    IKFailureCode.INVALID_LOCK,
                    f"locked joint {joint.name!r} is outside URDF limits",
                )
            positions[index] = lock.position
            locked.append(True)
        return positions, tuple(locked)

    def _line_search(
        self,
        chain: SerialChain,
        positions: FloatArray,
        delta: FloatArray,
        locked_mask: tuple[bool, ...],
        target_position: FloatArray,
        target_quaternion: tuple[float, float, float, float],
        weights: FloatArray,
    ) -> FloatArray:
        current = _evaluate(chain, positions)
        current_pose = _pose_from_transform(chain.base_link, current.transform)
        current_error = np.concatenate(
            (
                target_position - current.transform[:3, 3],
                orientation_residual_xyzw(target_quaternion, current_pose.quat_xyzw),
            )
        )
        # Squaring a representable tiny residual can underflow to zero and
        # make every improving line-search candidate appear equally good.
        current_cost = math.hypot(*(weights * current_error))
        best = positions.copy()
        best_cost = current_cost
        for scale in (1.0, 0.5, 0.25, 0.125):
            candidate = _project_limits(chain, positions + scale * delta, locked_mask)
            evaluation = _evaluate(chain, candidate)
            pose = _pose_from_transform(chain.base_link, evaluation.transform)
            error = np.concatenate(
                (
                    target_position - evaluation.transform[:3, 3],
                    orientation_residual_xyzw(target_quaternion, pose.quat_xyzw),
                )
            )
            cost = math.hypot(*(weights * error))
            if cost < best_cost:
                best = candidate
                best_cost = cost
        return best

    def _response_identity(self, request: IKRequest) -> _ResponseIdentity:
        return {
            "request_id": request.request_id,
            "run_id": request.run_id,
            "generation": request.generation,
            "robot_entity_id": request.robot_entity_id,
            "base_frame_id": request.base_frame_id,
            "tip_frame_id": request.tip_frame_id,
            "solver_id": PORTABLE_SOLVER_ID,
            "solver_version": PORTABLE_SOLVER_VERSION,
            "solver_distribution": _DISTRIBUTION,
            "algorithm": PORTABLE_ALGORITHM,
            "model_digest": self._model_digest,
        }

    def _failure(
        self,
        request: IKRequest,
        status: SolveStatus,
        failure_code: IKFailureCode,
        message: str,
        *,
        started: float,
        iterations: int = 0,
        diagnostics: tuple[str, ...] = (),
    ) -> IKSolveResponse:
        return IKSolveResponse(
            **self._response_identity(request),
            status=status,
            solutions=(),
            iterations=iterations,
            elapsed_s=max(0.0, self._clock() - started),
            collision_mode=request.collision_mode,
            collision_check_performed=False,
            world_revision=None,
            geometry_transform_revision=None,
            failure_code=failure_code,
            message=message,
            diagnostics=diagnostics,
        )

    def _ensure_open(self) -> None:
        with self._state_lock:
            self._ensure_open_unlocked()

    def _ensure_open_unlocked(self) -> None:
        if self._closed:
            raise RuntimeError("portable kinematics solver is closed")


class PortableKinematicsSolverFactory:
    @property
    def descriptor(self) -> KinematicsSolverDescriptor:
        return portable_solver_descriptor()

    def create(self, model: KinematicsModel, config: Mapping[str, object]) -> PortableKinematicsSolver:
        return PortableKinematicsSolver(model, config)


def solver_factory() -> PortableKinematicsSolverFactory:
    return PortableKinematicsSolverFactory()


def _evaluate(chain: SerialChain, positions: FloatArray) -> _Evaluation:
    transform = identity_transform()
    origins: list[FloatArray] = []
    axes: list[FloatArray] = []
    active_index = 0
    for joint in chain.joints:
        transform = transform @ origin_transform(joint.origin_xyz_m, joint.origin_rpy_rad)
        if joint.joint_type is JointType.FIXED:
            continue
        axis = transform[:3, :3] @ np.asarray(joint.axis_xyz, dtype=np.float64)
        origins.append(transform[:3, 3].copy())
        axes.append(axis)
        value = float(positions[active_index])
        active_index += 1
        if joint.joint_type in {JointType.REVOLUTE, JointType.CONTINUOUS}:
            transform = transform @ revolute_transform(joint.axis_xyz, value)
        else:
            transform = transform @ prismatic_transform(joint.axis_xyz, value)
    return _Evaluation(transform=transform, joint_origins=tuple(origins), joint_axes=tuple(axes))


def _jacobian(chain: SerialChain, evaluation: _Evaluation) -> FloatArray:
    active = chain.active_joints
    jacobian = np.zeros((6, len(active)), dtype=np.float64)
    endpoint = evaluation.transform[:3, 3]
    for index, joint in enumerate(active):
        axis = evaluation.joint_axes[index]
        if joint.joint_type in {JointType.REVOLUTE, JointType.CONTINUOUS}:
            jacobian[:3, index] = np.cross(axis, endpoint - evaluation.joint_origins[index])
            jacobian[3:, index] = axis
        else:
            jacobian[:3, index] = axis
    return jacobian


def _pose_from_transform(reference_frame_id: str, transform: FloatArray) -> Pose:
    xyz = (float(transform[0, 3]), float(transform[1, 3]), float(transform[2, 3]))
    return Pose(
        reference_frame_id=reference_frame_id,
        xyz_m=xyz,
        quat_xyzw=matrix_to_quat_xyzw(transform[:3, :3]),
    )


def _initial_positions(joints: tuple[UrdfJoint, ...], seed: int | None) -> FloatArray:
    generator = random.Random(seed) if seed is not None else None
    values: list[float] = []
    for joint in joints:
        if generator is not None:
            if joint.joint_type is JointType.CONTINUOUS:
                values.append(generator.uniform(-math.pi, math.pi))
            else:
                assert joint.lower is not None and joint.upper is not None
                values.append(generator.uniform(joint.lower, joint.upper))
        elif joint.joint_type is JointType.CONTINUOUS:
            values.append(0.0)
        else:
            assert joint.lower is not None and joint.upper is not None
            values.append(min(max(0.0, joint.lower), joint.upper))
    return np.asarray(values, dtype=np.float64)


def _project_limits(
    chain: SerialChain,
    positions: FloatArray,
    locked: tuple[bool, ...],
) -> FloatArray:
    projected = positions.copy()
    for index, joint in enumerate(chain.active_joints):
        if locked[index]:
            continue
        if joint.joint_type is JointType.CONTINUOUS:
            projected[index] = math.atan2(math.sin(float(projected[index])), math.cos(float(projected[index])))
        else:
            assert joint.lower is not None and joint.upper is not None
            projected[index] = float(np.clip(projected[index], joint.lower, joint.upper))
    return projected


def _within_limit(joint: UrdfJoint, value: float) -> bool:
    if not math.isfinite(value):
        return False
    if joint.joint_type is JointType.CONTINUOUS:
        return True
    assert joint.lower is not None and joint.upper is not None
    return joint.lower - 1e-12 <= value <= joint.upper + 1e-12


def _any_at_limit(chain: SerialChain, positions: FloatArray, locked: tuple[bool, ...]) -> bool:
    for index, joint in enumerate(chain.active_joints):
        if locked[index] or joint.joint_type is JointType.CONTINUOUS:
            continue
        assert joint.lower is not None and joint.upper is not None
        value = float(positions[index])
        if math.isclose(value, joint.lower, abs_tol=1e-9) or math.isclose(value, joint.upper, abs_tol=1e-9):
            return True
    return False


def _cancelled(cancellation: SolveCancellation | None) -> bool:
    return cancellation is not None and cancellation.is_cancelled()


def _residual_diagnostics(position_m: float, orientation_rad: float) -> tuple[str, ...]:
    values: list[str] = []
    if math.isfinite(position_m):
        values.append(f"position_residual_m={position_m:.9g}")
    if math.isfinite(orientation_rad):
        values.append(f"orientation_residual_rad={orientation_rad:.9g}")
    return tuple(values)


def _parse_config(config: Mapping[str, object]) -> _SolverConfig:
    if not isinstance(config, Mapping):
        raise TypeError("portable solver config must be a mapping")
    allowed = {
        "damping",
        "position_weight",
        "orientation_weight",
        "max_angular_step_rad",
        "max_linear_step_m",
    }
    unknown = set(config) - allowed
    if unknown:
        raise ValueError(f"portable solver config contains unknown field {sorted(unknown)[0]!r}")
    return _SolverConfig(
        damping=_bounded_positive_config(config.get("damping", 0.03), "damping", 100.0),
        position_weight=_bounded_positive_config(config.get("position_weight", 1.0), "position_weight", 1e6),
        orientation_weight=_bounded_positive_config(
            config.get("orientation_weight", 1.0), "orientation_weight", 1e6
        ),
        max_angular_step_rad=_bounded_positive_config(
            config.get("max_angular_step_rad", 0.25), "max_angular_step_rad", 2.0 * math.pi
        ),
        max_linear_step_m=_bounded_positive_config(
            config.get("max_linear_step_m", 0.05), "max_linear_step_m", 100.0
        ),
    )


def _positive_config(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{label} must be positive finite numeric")
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{label} must be positive finite numeric")
    return result


def _bounded_positive_config(value: object, label: str, maximum: float) -> float:
    result = _positive_config(value, label)
    if result > maximum:
        raise ValueError(f"{label} must not exceed {maximum:g}")
    return result


__all__ = ("PortableKinematicsSolver", "PortableKinematicsSolverFactory", "solver_factory")
