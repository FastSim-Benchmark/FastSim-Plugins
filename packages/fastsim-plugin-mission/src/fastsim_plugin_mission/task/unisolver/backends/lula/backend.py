from __future__ import annotations

import time
from collections.abc import Callable
from threading import RLock
from typing import Any

from fastsim_plugin_mission.task.unisolver.arm.types import (
    BatchIkRequest,
    BatchIkResult,
    FkRequest,
    FkResult,
    IkRequest,
    IkResult,
    IkSolution,
    PlanStatus,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import (
    LulaBindings,
    load_lula_bindings,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.config import LulaConfig
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.models import JointState, Pose, RobotRootState


def _vector(value: Any) -> tuple[float, ...]:
    if hasattr(value, "tolist"):
        value = value.tolist()
    while (
        isinstance(value, (list, tuple))
        and len(value) == 1
        and isinstance(value[0], (list, tuple))
    ):
        value = value[0]
    return tuple(float(item) for item in value)


def _vector3(value: Any) -> tuple[float, float, float]:
    vector = _vector(value)
    return vector[0], vector[1], vector[2]


def _vector4(value: Any) -> tuple[float, float, float, float]:
    vector = _vector(value)
    return vector[0], vector[1], vector[2], vector[3]


def _aligned_position(
    state: JointState,
    joint_names: tuple[str, ...],
) -> tuple[float, ...] | None:
    positions = dict(zip(state.joint_names, state.position, strict=False))
    if any(name not in positions for name in joint_names):
        return None
    return tuple(positions[name] for name in joint_names)


def _aligned_values(
    state: JointState,
    values: tuple[float, ...],
    joint_names: tuple[str, ...],
) -> tuple[float, ...] | None:
    positions = dict(zip(state.joint_names, values, strict=False))
    if any(name not in positions for name in joint_names):
        return None
    return tuple(positions[name] for name in joint_names)


class LulaBackend:
    """Isaac Sim Lula adapter for collision-free IK and FK.

    The adapter owns no USD prim or Articulation. Robot topology comes only
    from the configured Lula robot-description YAML and URDF files.
    """

    descriptor = SolverDescriptor(
        backend_id="lula",
        backend_version="0.1",
        capabilities=frozenset({Capability.ARM_IK, Capability.ARM_FK}),
        thread_safe=False,
    )

    def __init__(
        self,
        config: LulaConfig,
        *,
        bindings_loader: Callable[[], LulaBindings] = load_lula_bindings,
    ) -> None:
        self.config = config
        self._bindings = bindings_loader()
        self._solver = self._bindings.kinematics_solver_cls(
            robot_description_path=str(config.robot_description_path),
            urdf_path=str(config.urdf_path),
        )
        self._joint_names = tuple(str(name) for name in self._solver.get_joint_names())
        self._frame_names = tuple(str(name) for name in self._solver.get_all_frame_names())
        self._closed = False
        self._lock = RLock()

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._joint_names

    @property
    def frame_names(self) -> tuple[str, ...]:
        return self._frame_names

    def supports(self, capability: Capability) -> bool:
        return Capability(capability) in self.descriptor.capabilities

    def close(self) -> None:
        with self._lock:
            self._closed = True

    def solve_ik(self, request: IkRequest) -> IkResult:
        with self._lock:
            if self._closed:
                return _ik_error("Lula backend is closed")
            warm_start = _aligned_position(request.current_state, self._joint_names)
            if warm_start is None:
                return _ik_error(_missing_joint_message(request.current_state))
            retract = (
                None
                if request.retract_position is None
                else _aligned_values(
                    request.current_state,
                    request.retract_position,
                    self._joint_names,
                )
            )
            if request.retract_position is not None and retract is None:
                return _ik_error(_missing_joint_message(request.current_state))
            root = request.robot_root or RobotRootState.identity(
                request.current_state.robot_id,
                request.current_state.frame_id,
                revision=request.current_state.revision,
            )
            self._set_robot_root(root)
            self._set_retract_seed(retract)
            started = time.perf_counter()
            for index, goal in enumerate(request.goals):
                solution, success = self._compute_ik(goal, warm_start)
                if success:
                    return IkResult(
                        status=PlanStatus.SUCCESS,
                        solution=IkSolution(
                            joint_names=self._joint_names,
                            position=solution,
                            goal_index=index,
                        ),
                        solve_time_s=time.perf_counter() - started,
                        diagnostics={"attempted_goals": index + 1},
                    )
            return IkResult(
                status=PlanStatus.INFEASIBLE,
                solve_time_s=time.perf_counter() - started,
                diagnostics={"attempted_goals": len(request.goals)},
            )

    def solve_batch_ik(self, request: BatchIkRequest) -> BatchIkResult:
        with self._lock:
            if self._closed:
                return BatchIkResult(
                    tuple(_ik_error("Lula backend is closed") for _ in request.goals)
                )
            warm_start = _aligned_position(request.current_state, self._joint_names)
            if warm_start is None:
                error = _ik_error(_missing_joint_message(request.current_state))
                return BatchIkResult(tuple(error for _ in request.goals))
            retract = (
                None
                if request.retract_position is None
                else _aligned_values(
                    request.current_state,
                    request.retract_position,
                    self._joint_names,
                )
            )
            if request.retract_position is not None and retract is None:
                error = _ik_error(_missing_joint_message(request.current_state))
                return BatchIkResult(tuple(error for _ in request.goals))
            root = request.robot_root or RobotRootState.identity(
                request.current_state.robot_id,
                request.current_state.frame_id,
                revision=request.current_state.revision,
            )
            self._set_robot_root(root)
            self._set_retract_seed(retract)
            results = []
            for index, goal in enumerate(request.goals):
                started = time.perf_counter()
                solution, success = self._compute_ik(goal, warm_start)
                results.append(
                    IkResult(
                        status=(
                            PlanStatus.SUCCESS if success else PlanStatus.INFEASIBLE
                        ),
                        solution=(
                            IkSolution(
                                joint_names=self._joint_names,
                                position=solution,
                                goal_index=index,
                            )
                            if success
                            else None
                        ),
                        solve_time_s=time.perf_counter() - started,
                    )
                )
            return BatchIkResult(tuple(results))

    def solve_fk(self, request: FkRequest) -> FkResult:
        with self._lock:
            root = request.robot_root or RobotRootState.identity(
                request.state.robot_id,
                request.state.frame_id,
                revision=request.state.revision,
            )
            self._set_robot_root(root)
            positions = dict(zip(request.state.joint_names, request.state.position, strict=False))
            ordered = tuple(positions[name] for name in self._joint_names)
            end_effector = self._compute_fk(
                self.config.end_effector_frame,
                ordered,
                request.state,
            )
            links = {
                name: self._compute_fk(name, ordered, request.state)
                for name in request.link_names
            }
            return FkResult(end_effector_pose=end_effector, link_poses=links)

    def _set_robot_root(self, root: RobotRootState) -> None:
        np = self._bindings.numpy
        scale = float(self.config.meters_per_stage_unit)
        self._solver.set_robot_base_pose(
            np.asarray(root.pose.position, dtype=np.float64) / scale,
            np.asarray(root.pose.quaternion, dtype=np.float64),
        )

    def _set_retract_seed(self, retract: tuple[float, ...] | None) -> None:
        np = self._bindings.numpy
        seeds = (
            np.empty((0, len(self._joint_names)), dtype=np.float64)
            if retract is None
            else np.asarray((retract,), dtype=np.float64)
        )
        self._solver.set_default_cspace_seeds(seeds)

    def _compute_ik(
        self,
        goal: Pose,
        warm_start: tuple[float, ...],
    ) -> tuple[tuple[float, ...], bool]:
        np = self._bindings.numpy
        scale = float(self.config.meters_per_stage_unit)
        position_tolerance = self.config.position_tolerance
        solution, success = self._solver.compute_inverse_kinematics(
            frame_name=self.config.end_effector_frame,
            target_position=np.asarray(goal.position, dtype=np.float64) / scale,
            target_orientation=np.asarray(goal.quaternion, dtype=np.float64),
            warm_start=np.asarray(warm_start, dtype=np.float64),
            position_tolerance=(
                None
                if position_tolerance is None
                else float(position_tolerance) / scale
            ),
            orientation_tolerance=self.config.orientation_tolerance,
        )
        return _vector(solution), bool(success)

    def _compute_fk(
        self,
        frame_name: str,
        joint_positions: tuple[float, ...],
        state: JointState,
    ) -> Pose:
        np = self._bindings.numpy
        position, rotation = self._solver.compute_forward_kinematics(
            frame_name,
            np.asarray(joint_positions, dtype=np.float64),
        )
        quaternion = self._bindings.rot_matrices_to_quats(rotation)
        scale = float(self.config.meters_per_stage_unit)
        canonical_position = _vector3(position)
        return Pose(
            state.frame_id,
            (
                canonical_position[0] * scale,
                canonical_position[1] * scale,
                canonical_position[2] * scale,
            ),
            _vector4(quaternion),
        )


def _ik_error(message: str) -> IkResult:
    return IkResult(
        status=PlanStatus.ERROR,
        diagnostics={"backend_error": message},
    )


def _missing_joint_message(state: JointState) -> str:
    return f"joint state is missing Lula active joints for robot {state.robot_id!r}"


__all__ = ["LulaBackend"]
