"""Analytic Lula bindings used only by Mission tests."""

from __future__ import annotations

import math
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import yaml

from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import LulaBindings


def _yaw_from_wxyz(quaternion: np.ndarray) -> float:
    w, x, y, z = (float(value) for value in quaternion)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _rotation_z(yaw: float) -> np.ndarray:
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return np.asarray(
        ((cosine, -sine, 0.0), (sine, cosine, 0.0), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )


def rotation_matrices_to_quaternions(rotation: np.ndarray) -> np.ndarray:
    yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    return np.asarray(
        (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)),
        dtype=np.float64,
    )


class AnalyticPlanarLulaSolver:
    """Asset-backed Lula test double with independent analytic 2R kinematics."""

    def __init__(
        self,
        *,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        description = yaml.safe_load(Path(robot_description_path).read_text())
        self._joint_names = tuple(str(name) for name in description["cspace"])
        expected_scale = float(description["test_meters_per_stage_unit"])
        if not math.isclose(meters_per_stage_unit, expected_scale):
            raise ValueError("analytic Lula stage-unit scale does not match its asset")
        self._meters_per_stage_unit = float(meters_per_stage_unit)

        root = ElementTree.parse(urdf_path).getroot()
        self._frame_names = tuple(
            str(link.attrib["name"]) for link in root.findall("link")
        )
        origins = {
            str(joint.attrib["name"]): tuple(
                float(value)
                for value in joint.find("origin").attrib["xyz"].split()
            )
            for joint in root.findall("joint")
        }
        self._link_lengths = (origins["joint_b"][0], origins["tool_fixed"][0])
        self.base_position = np.zeros(3, dtype=np.float64)
        self.base_quaternion = np.asarray((1.0, 0.0, 0.0, 0.0))
        self.default_seeds = np.empty((0, len(self._joint_names)))

    def get_joint_names(self) -> list[str]:
        return list(self._joint_names)

    def get_all_frame_names(self) -> list[str]:
        return list(self._frame_names)

    def set_robot_base_pose(
        self,
        position: np.ndarray,
        quaternion: np.ndarray,
    ) -> None:
        self.base_position = np.asarray(position, dtype=np.float64)
        self.base_quaternion = np.asarray(quaternion, dtype=np.float64)

    def set_default_cspace_seeds(self, seeds: np.ndarray) -> None:
        self.default_seeds = np.asarray(seeds, dtype=np.float64)

    def compute_forward_kinematics(
        self,
        frame_name: str,
        joint_positions: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        q1, q2 = (float(value) for value in joint_positions)
        first, second = self._link_lengths
        if frame_name == "base" or frame_name == "link_1":
            local_position = (0.0, 0.0, 0.0)
            local_yaw = 0.0 if frame_name == "base" else q1
        elif frame_name == "link_2":
            local_position = (first * math.cos(q1), first * math.sin(q1), 0.0)
            local_yaw = q1 + q2
        elif frame_name == "tool":
            local_position = (
                first * math.cos(q1) + second * math.cos(q1 + q2),
                first * math.sin(q1) + second * math.sin(q1 + q2),
                0.0,
            )
            local_yaw = q1 + q2
        else:
            raise ValueError(f"unknown virtual robot frame: {frame_name}")

        root_yaw = _yaw_from_wxyz(self.base_quaternion)
        cosine = math.cos(root_yaw)
        sine = math.sin(root_yaw)
        x, y, z = local_position
        stage_position = np.asarray(
            (
                self.base_position[0]
                + (cosine * x - sine * y) / self._meters_per_stage_unit,
                self.base_position[1]
                + (sine * x + cosine * y) / self._meters_per_stage_unit,
                self.base_position[2] + z / self._meters_per_stage_unit,
            ),
            dtype=np.float64,
        )
        return stage_position, _rotation_z(root_yaw + local_yaw)

    def compute_inverse_kinematics(
        self,
        **kwargs: object,
    ) -> tuple[np.ndarray, bool]:
        target = np.asarray(kwargs["target_position"], dtype=np.float64)
        warm_start = np.asarray(kwargs["warm_start"], dtype=np.float64)
        root_yaw = _yaw_from_wxyz(self.base_quaternion)
        world_delta = (
            target[:2] - self.base_position[:2]
        ) * self._meters_per_stage_unit
        cosine = math.cos(root_yaw)
        sine = math.sin(root_yaw)
        x = cosine * world_delta[0] + sine * world_delta[1]
        y = -sine * world_delta[0] + cosine * world_delta[1]

        first, second = self._link_lengths
        cosine_q2 = (x * x + y * y - first * first - second * second) / (
            2.0 * first * second
        )
        if cosine_q2 < -1.0 - 1.0e-12 or cosine_q2 > 1.0 + 1.0e-12:
            return warm_start.copy(), False
        cosine_q2 = min(1.0, max(-1.0, cosine_q2))
        magnitude_q2 = math.acos(cosine_q2)
        candidates = tuple(
            self._candidate(x, y, signed_q2)
            for signed_q2 in (magnitude_q2, -magnitude_q2)
        )
        selected = min(
            candidates,
            key=lambda candidate: sum(
                _angle_distance(value, seed) ** 2
                for value, seed in zip(candidate, warm_start, strict=False)
            ),
        )
        return np.asarray(selected, dtype=np.float64), True

    def _candidate(self, x: float, y: float, q2: float) -> tuple[float, float]:
        first, second = self._link_lengths
        q1 = math.atan2(y, x) - math.atan2(
            second * math.sin(q2),
            first + second * math.cos(q2),
        )
        return _wrap_angle(q1), _wrap_angle(q2)


class AnalyticPlanarTrajectoryGenerator:
    """Minimal trajectory seam; analytic tests exercise kinematics only."""

    def __init__(
        self,
        *,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        self._solver = AnalyticPlanarLulaSolver(
            robot_description_path=robot_description_path,
            urdf_path=urdf_path,
            meters_per_stage_unit=meters_per_stage_unit,
        )

    def get_active_joints(self) -> list[str]:
        return self._solver.get_joint_names()

    def set_c_space_velocity_limits(self, _values: np.ndarray) -> None:
        return None

    def set_c_space_acceleration_limits(self, _values: np.ndarray) -> None:
        return None

    def set_c_space_jerk_limits(self, _values: np.ndarray) -> None:
        return None

    def set_c_space_trajectory_generator_solver_param(
        self,
        _name: str,
        _value: float,
    ) -> None:
        return None

    def compute_task_space_trajectory_from_path_spec(
        self,
        _path: object,
        _frame_name: str,
    ) -> None:
        return None


def _wrap_angle(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def _angle_distance(left: float, right: float) -> float:
    return _wrap_angle(left - right)


def analytic_lula_bindings() -> LulaBindings:
    return LulaBindings(
        numpy=np,
        kinematics_solver_cls=AnalyticPlanarLulaSolver,
        task_space_trajectory_generator_cls=AnalyticPlanarTrajectoryGenerator,
        build_composite_task_space_path=lambda start, positions, orientations: (
            start,
            positions,
            orientations,
        ),
        rot_matrices_to_quats=rotation_matrices_to_quaternions,
    )


__all__ = ["AnalyticPlanarLulaSolver", "analytic_lula_bindings"]
