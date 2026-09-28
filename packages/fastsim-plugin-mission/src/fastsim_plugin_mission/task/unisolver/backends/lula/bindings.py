from __future__ import annotations

import importlib
import os
import sys
from collections.abc import Callable
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Any

from fastsim_plugin_mission.task.unisolver.solver_versions import require_solver_version


@dataclass(frozen=True, slots=True)
class LulaBindings:
    numpy: Any
    kinematics_solver_cls: Any
    task_space_trajectory_generator_cls: Any
    build_composite_task_space_path: Callable[[Any, Any, Any], Any]
    rot_matrices_to_quats: Callable[[Any], Any]


class _NativeLulaKinematicsSolver:
    """Mission-owned unit/frame adapter over the standalone Lula API."""

    def __init__(
        self,
        *,
        lula_module: ModuleType,
        numpy_module: Any,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        self._lula = lula_module
        self._np = numpy_module
        self._meters_per_stage_unit = float(meters_per_stage_unit)
        self._robot_description = lula_module.load_robot(
            robot_description_path,
            urdf_path,
        )
        self._kinematics = self._robot_description.kinematics()
        self._ik_config = lula_module.CyclicCoordDescentIkConfig()
        self._default_position_tolerance = float(self._ik_config.position_tolerance)
        self._default_orientation_tolerance = float(self._ik_config.orientation_tolerance)
        self._default_ccd_orientation_weight = float(self._ik_config.ccd_orientation_weight)
        self._default_bfgs_orientation_weight = float(self._ik_config.bfgs_orientation_weight)
        self._default_cspace_seeds: list[Any] = []
        self._base_position_m = numpy_module.zeros(3, dtype=numpy_module.float64)
        self._base_rotation = numpy_module.eye(3, dtype=numpy_module.float64)

    def get_joint_names(self) -> list[str]:
        return [
            str(self._robot_description.c_space_coord_name(index))
            for index in range(self._robot_description.num_c_space_coords())
        ]

    def get_all_frame_names(self) -> list[str]:
        return [str(name) for name in self._kinematics.frame_names()]

    def set_robot_base_pose(self, position: Any, quaternion: Any) -> None:
        np = self._np
        self._base_position_m = np.asarray(position, dtype=np.float64) * self._meters_per_stage_unit
        self._base_rotation = _quaternion_to_rotation_matrix(np, quaternion)

    def set_default_cspace_seeds(self, seeds: Any) -> None:
        np = self._np
        values = np.asarray(seeds, dtype=np.float64)
        self._default_cspace_seeds = [row.copy() for row in values]

    def compute_forward_kinematics(
        self,
        frame_name: str,
        joint_positions: Any,
    ) -> tuple[Any, Any]:
        np = self._np
        local = self._kinematics.pose(
            np.expand_dims(np.asarray(joint_positions, dtype=np.float64), 1),
            frame_name,
        )
        position_m = self._base_rotation @ local.translation + self._base_position_m
        rotation = self._base_rotation @ local.rotation.matrix()
        return position_m / self._meters_per_stage_unit, rotation

    def compute_inverse_kinematics(
        self,
        *,
        frame_name: str,
        target_position: Any,
        target_orientation: Any = None,
        warm_start: Any = None,
        position_tolerance: float | None = None,
        orientation_tolerance: float | None = None,
    ) -> tuple[Any, bool]:
        np = self._np
        config = self._ik_config
        config.position_tolerance = (
            self._default_position_tolerance
            if position_tolerance is None
            else float(position_tolerance) * self._meters_per_stage_unit
        )

        if target_orientation is None:
            target_rotation = np.eye(3, dtype=np.float64)
            config.orientation_tolerance = 2.0
            config.ccd_orientation_weight = 0.0
            config.bfgs_orientation_weight = 0.0
        else:
            target_rotation = _quaternion_to_rotation_matrix(
                np,
                target_orientation,
            )
            config.orientation_tolerance = (
                self._default_orientation_tolerance
                if orientation_tolerance is None
                else _radians_to_lula_orientation_tolerance(
                    np,
                    float(orientation_tolerance),
                )
            )
            config.ccd_orientation_weight = self._default_ccd_orientation_weight
            config.bfgs_orientation_weight = self._default_bfgs_orientation_weight

        target_position_m = np.asarray(target_position, dtype=np.float64) * self._meters_per_stage_unit
        inverse_base_rotation = self._base_rotation.T
        relative_position = inverse_base_rotation @ (target_position_m - self._base_position_m)
        relative_rotation = inverse_base_rotation @ target_rotation
        target_pose = self._lula.Pose3(
            self._lula.Rotation3(relative_rotation),
            relative_position,
        )

        seeds = []
        if warm_start is not None:
            seeds.append(np.asarray(warm_start, dtype=np.float64))
        seeds.extend(self._default_cspace_seeds)
        config.cspace_seeds = seeds
        result = self._lula.compute_ik_ccd(
            self._kinematics,
            target_pose,
            frame_name,
            config,
        )
        return result.cspace_position, bool(result.success)


class _NativeLulaTrajectory:
    def __init__(self, trajectory: Any) -> None:
        self._trajectory = trajectory

    @property
    def start_time(self) -> float:
        return float(self._trajectory.domain().lower)

    @property
    def end_time(self) -> float:
        return float(self._trajectory.domain().upper)

    def get_joint_targets(self, sample_time: float) -> tuple[Any, Any] | None:
        if sample_time < self.start_time or sample_time > self.end_time:
            return None
        return (
            self._trajectory.eval(sample_time, 0),
            self._trajectory.eval(sample_time, 1),
        )

    def get_joint_accelerations(self, sample_time: float) -> Any:
        if sample_time < self.start_time or sample_time > self.end_time:
            raise ValueError("acceleration sample is outside the native trajectory")
        return self._trajectory.eval(sample_time, 2)


class _NativeLulaTaskSpaceTrajectoryGenerator:
    """Task-space conversion and time parameterization using native Lula."""

    def __init__(
        self,
        *,
        lula_module: ModuleType,
        numpy_module: Any,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        del meters_per_stage_unit
        self._lula = lula_module
        self._np = numpy_module
        self._robot_description = lula_module.load_robot(
            robot_description_path,
            urdf_path,
        )
        self._kinematics = self._robot_description.kinematics()
        self._trajectory_generator = lula_module.create_c_space_trajectory_generator(self._kinematics)
        self._path_conversion_config = lula_module.TaskSpacePathConversionConfig()

    def get_active_joints(self) -> list[str]:
        return [
            str(self._robot_description.c_space_coord_name(index))
            for index in range(self._robot_description.num_c_space_coords())
        ]

    def set_c_space_velocity_limits(self, values: Any) -> None:
        self._trajectory_generator.set_velocity_limits(self._np.asarray(values, dtype=self._np.float64))

    def set_c_space_position_limits(self, lower: Any, upper: Any) -> None:
        self._trajectory_generator.set_position_limits(
            self._np.asarray(lower, dtype=self._np.float64),
            self._np.asarray(upper, dtype=self._np.float64),
        )

    def compute_c_space_trajectory(self, waypoints: Any) -> _NativeLulaTrajectory | None:
        trajectory = self._trajectory_generator.generate_trajectory(self._np.asarray(waypoints, dtype=float))
        return None if trajectory is None else _NativeLulaTrajectory(trajectory)

    def set_c_space_acceleration_limits(self, values: Any) -> None:
        self._trajectory_generator.set_acceleration_limits(self._np.asarray(values, dtype=self._np.float64))

    def set_c_space_jerk_limits(self, values: Any) -> None:
        self._trajectory_generator.set_jerk_limits(self._np.asarray(values, dtype=self._np.float64))

    def set_c_space_trajectory_generator_solver_param(
        self,
        name: str,
        value: float,
    ) -> None:
        accepted = self._trajectory_generator.set_solver_param(name, value)
        if not accepted:
            raise ValueError(f"Lula rejected trajectory solver parameter {name!r}")

    def compute_task_space_trajectory_from_path_spec(
        self,
        path_spec: Any,
        frame_name: str,
    ) -> _NativeLulaTrajectory | None:
        if not isinstance(path_spec, self._lula.CompositePathSpec):
            raise TypeError("Lula task-space planning requires CompositePathSpec")
        c_space_path = self._lula.convert_composite_path_spec_to_c_space(
            path_spec,
            self._kinematics,
            frame_name,
            self._path_conversion_config,
        )
        if c_space_path is None:
            return None
        trajectory = self._trajectory_generator.generate_trajectory(c_space_path.waypoints())
        if trajectory is None:
            return None
        return _NativeLulaTrajectory(trajectory)


def _find_lula_prebundle() -> Path | None:
    isaac_path = os.environ.get("ISAAC_PATH")
    if not isaac_path:
        with suppress(ModuleNotFoundError):
            importlib.import_module("isaacsim")
        isaac_path = os.environ.get("ISAAC_PATH")
    if not isaac_path:
        return None

    root = Path(isaac_path)
    candidates = [
        root / "exts" / "isaacsim.robot_motion.lula" / "pip_prebundle",
        root / "extsDeprecated" / "isaacsim.robot_motion.lula" / "pip_prebundle",
    ]
    for parent in ("extscache", "extsDeprecated", "exts"):
        candidates.extend(sorted((root / parent).glob("isaacsim.robot_motion.lula*/pip_prebundle")))
    for candidate in candidates:
        if candidate.is_dir() and any(candidate.glob("lula*")):
            return candidate
    return None


def _load_lula_module() -> ModuleType:
    try:
        return importlib.import_module("lula")
    except ModuleNotFoundError as exc:
        if exc.name != "lula":
            raise

    prebundle = _find_lula_prebundle()
    if prebundle is not None and str(prebundle) not in sys.path:
        sys.path.insert(0, str(prebundle))
        importlib.invalidate_caches()
    try:
        return importlib.import_module("lula")
    except ModuleNotFoundError as exc:
        if exc.name != "lula":
            raise
        raise ModuleNotFoundError(
            "Isaac Sim does not expose the bundled Lula Python module; "
            "expected isaacsim.robot_motion.lula/pip_prebundle under ISAAC_PATH"
        ) from exc


def _quaternion_to_rotation_matrix(np: Any, value: Any) -> Any:
    quaternion = np.asarray(value, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(norm) or norm <= 0.0:
        raise ValueError("Lula quaternion must be finite and non-zero")
    w, x, y, z = quaternion / norm
    return np.asarray(
        (
            (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)),
            (2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)),
            (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )


def _rotation_matrix_to_quaternion(np: Any, value: Any) -> Any:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("Lula rotation matrix must be a finite 3x3 matrix")
    candidates = np.asarray(
        (
            1.0 + matrix[0, 0] + matrix[1, 1] + matrix[2, 2],
            1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2],
            1.0 - matrix[0, 0] + matrix[1, 1] - matrix[2, 2],
            1.0 - matrix[0, 0] - matrix[1, 1] + matrix[2, 2],
        ),
        dtype=np.float64,
    )
    index = int(np.argmax(candidates))
    root = float(np.sqrt(max(0.0, candidates[index]))) * 0.5
    if root <= 1.0e-15:
        raise ValueError("Lula rotation matrix produced a degenerate quaternion")
    denominator = 4.0 * root
    if index == 0:
        quaternion = np.asarray(
            (
                root,
                (matrix[2, 1] - matrix[1, 2]) / denominator,
                (matrix[0, 2] - matrix[2, 0]) / denominator,
                (matrix[1, 0] - matrix[0, 1]) / denominator,
            )
        )
    elif index == 1:
        quaternion = np.asarray(
            (
                (matrix[2, 1] - matrix[1, 2]) / denominator,
                root,
                (matrix[0, 1] + matrix[1, 0]) / denominator,
                (matrix[0, 2] + matrix[2, 0]) / denominator,
            )
        )
    elif index == 2:
        quaternion = np.asarray(
            (
                (matrix[0, 2] - matrix[2, 0]) / denominator,
                (matrix[0, 1] + matrix[1, 0]) / denominator,
                root,
                (matrix[1, 2] + matrix[2, 1]) / denominator,
            )
        )
    else:
        quaternion = np.asarray(
            (
                (matrix[1, 0] - matrix[0, 1]) / denominator,
                (matrix[0, 2] + matrix[2, 0]) / denominator,
                (matrix[1, 2] + matrix[2, 1]) / denominator,
                root,
            )
        )
    quaternion /= np.linalg.norm(quaternion)
    return -quaternion if quaternion[0] < 0.0 else quaternion


def _radians_to_lula_orientation_tolerance(np: Any, value: float) -> float:
    return float(np.linalg.norm(np.subtract((1.0, 0.0), (np.cos(value), np.sin(value)))))


def load_lula_bindings() -> LulaBindings:
    """Load native Lula after the Isaac Sim application initialized."""

    import numpy as np

    require_solver_version("isaacsim")
    lula = _load_lula_module()

    def kinematics_solver_cls(**kwargs: Any) -> _NativeLulaKinematicsSolver:
        return _NativeLulaKinematicsSolver(
            lula_module=lula,
            numpy_module=np,
            **kwargs,
        )

    def task_space_trajectory_generator_cls(
        **kwargs: Any,
    ) -> _NativeLulaTaskSpaceTrajectoryGenerator:
        return _NativeLulaTaskSpaceTrajectoryGenerator(
            lula_module=lula,
            numpy_module=np,
            **kwargs,
        )

    def build_composite_task_space_path(
        start_position: Any,
        positions: Any,
        orientations: Any,
    ) -> Any:
        if len(positions) < 2 or len(positions) != len(orientations):
            raise ValueError("Lula composite task-space path requires aligned start and goal poses")
        composite = lula.create_composite_path_spec(np.asarray(start_position, dtype=np.float64))
        task_space = lula.create_task_space_path_spec(
            lula.Pose3(
                lula.Rotation3(*orientations[1]),
                np.asarray(positions[1], dtype=np.float64),
            )
        )
        for position, orientation in zip(
            positions[2:],
            orientations[2:],
            strict=True,
        ):
            task_space.add_linear_path(
                lula.Pose3(
                    lula.Rotation3(*orientation),
                    np.asarray(position, dtype=np.float64),
                )
            )
        composite.add_task_space_path_spec(
            task_space,
            lula.CompositePathSpec.TransitionMode.LINEAR_TASK_SPACE,
        )
        return composite

    return LulaBindings(
        numpy=np,
        kinematics_solver_cls=kinematics_solver_cls,
        task_space_trajectory_generator_cls=task_space_trajectory_generator_cls,
        build_composite_task_space_path=build_composite_task_space_path,
        rot_matrices_to_quats=lambda rotation: _rotation_matrix_to_quaternion(
            np,
            rotation,
        ),
    )


__all__ = ["LulaBindings", "load_lula_bindings"]
