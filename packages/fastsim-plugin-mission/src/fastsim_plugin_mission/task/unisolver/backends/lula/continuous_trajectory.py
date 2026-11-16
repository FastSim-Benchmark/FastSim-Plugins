"""Bounded C2 timing for captured paths that native Lula cannot interpolate.

An axis may arrive at its bound and remain there while other axes continue.
The shared reference preserves per-axis position hulls and analytically bounds
velocity, acceleration and jerk. Its changed Cartesian geometry must be
recertified by the caller; there is no stop-at-every-waypoint alternative.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

from fastsim_plugin_mission.trajectory._bounded_spline import BoundedSplineReference
from fastsim_plugin_mission.trajectory.model import TrajectoryError


class ContinuousLulaTrajectory:
    start_time = 0.0

    def __init__(
        self, waypoints: Any, names: tuple[str, ...],
        bounds: Mapping[str, tuple[float, float]], velocity: tuple[float, ...],
        acceleration: tuple[float, ...], jerk: tuple[float, ...], period: float,
        minimum_duration: float, max_samples: int, np: Any,
    ) -> None:
        values = np.asarray(waypoints, dtype=float)
        if (values.ndim != 2 or values.shape[1] != len(names) or len(values) < 2
                or not np.all(np.isfinite(values))
                or any(len(limits) != len(names) for limits in (velocity, acceleration, jerk))):
            raise TrajectoryError("INVALID_INPUT", "captured continuous timing requires complete finite coordinates")
        self._np = np
        self._first = values[0].copy()
        # Constant coordinates retain their exact capture bits. Only moving
        # coordinates need polynomial construction and derivative hulls.
        self._indices = tuple(int(i) for i in np.flatnonzero(np.ptp(values, axis=0) > 0.0)) or (0,)
        for index, name in enumerate(names):
            lower, upper = bounds[name]
            if np.any(values[:, index] < lower) or np.any(values[:, index] > upper):
                raise TrajectoryError("POSITION_LIMIT", f"captured path exceeds {name!r} position limits")
        projected_limits = tuple(np.asarray([limits[i] for i in self._indices])
                                 for limits in (velocity, acceleration, jerk))
        self.reference = BoundedSplineReference(
            values[:, list(self._indices)],
            [bounds[names[i]][0] for i in self._indices],
            [bounds[names[i]][1] for i in self._indices],
            projected_limits[0], projected_limits[1], projected_limits[2],
            period, minimum_duration, max_samples, np,
        )
        self.period = period
        self.sample_intervals = self.reference.sample_intervals
        self.end_time = self.reference.duration_s

    def _sample(self, time: float) -> tuple[Any, Any, Any] | None:
        if not math.isfinite(time) or not self.start_time <= time <= self.end_time:
            return None
        p, v, a = self.reference.at(time)
        position = self._first.copy()
        velocity, acceleration = self._np.zeros_like(position), self._np.zeros_like(position)
        position[list(self._indices)] = p
        velocity[list(self._indices)] = v
        acceleration[list(self._indices)] = a
        return position, velocity, acceleration

    def get_joint_targets(self, time: float) -> Any:
        sample = self._sample(time)
        return None if sample is None else sample[:2]

    def get_joint_accelerations(self, time: float) -> Any:
        sample = self._sample(time)
        if sample is None:
            raise ValueError("acceleration sample is outside the continuous trajectory")
        return sample[2]

    def validation_times(self) -> tuple[float, ...]:
        """Bounded dense reference checks, including every polynomial join."""
        return tuple(sorted({
            *(index * self.period / 4 for index in range(4 * self.sample_intervals)),
            self.end_time,
            *self.reference.knots_s,
        }))


def interpolated_targets(start: Mapping[str, Any], goal: Mapping[str, Any], alpha: float, np: Any) -> Any:
    """The original straight Cartesian path and shortest quaternion arcs."""
    result = {}
    for frame, target in goal.items():
        first = start[frame]
        qa, qb = np.asarray(first.quaternion, dtype=float), np.asarray(target.quaternion, dtype=float)
        qa, qb = qa / np.linalg.norm(qa), qb / np.linalg.norm(qb)
        dot = float(qa @ qb)
        if dot < 0:
            qb, dot = -qb, -dot
        angle = math.acos(min(1.0, dot))
        quaternion = ((1 - alpha) * qa + alpha * qb if angle < 1e-7 else
                      (math.sin((1 - alpha) * angle) * qa + math.sin(alpha * angle) * qb) / math.sin(angle))
        quaternion /= np.linalg.norm(quaternion)
        position = (1 - alpha) * np.asarray(first.position) + alpha * np.asarray(target.position)
        result[frame] = position, quaternion
    return result


def validate_cartesian_reference(
    trajectory: ContinuousLulaTrajectory, solver: Any, trajectory_names: tuple[str, ...],
    names: tuple[str, ...], start: Mapping[str, Any], goal: Mapping[str, Any],
    position_tolerance: float, rotation_tolerance: float, np: Any,
) -> bool:
    """Recertify all EEs at one shared progress, including nonidentity roots.

    This is a dense FK check, not a continuous collision certificate. Position
    and derivative bounds are provided separately by the analytic reference.
    """
    indices = tuple(trajectory_names.index(name) for name in names)
    translations = {frame: np.asarray(target.position) - np.asarray(start[frame].position)
                    for frame, target in goal.items()}
    primary = max(translations, key=lambda frame: float(np.linalg.norm(translations[frame])))
    distance = float(np.linalg.norm(translations[primary]))
    arcs = {}
    for frame in goal:
        qa, qb = (np.asarray(p.quaternion, dtype=float) for p in (start[frame], goal[frame]))
        qa, qb = qa / np.linalg.norm(qa), qb / np.linalg.norm(qb)
        if float(qa @ qb) < 0:
            qb = -qb
        angle = math.acos(min(1.0, float(qa @ qb)))
        arcs[frame] = qa, qb, angle
    if distance <= 1e-12:
        primary = max(arcs, key=lambda frame: arcs[frame][2])
    previous = 0.0
    for time in trajectory.validation_times():
        sample = trajectory.get_joint_targets(time)
        assert sample is not None
        q = sample[0][list(indices)]
        actual = {frame: solver.compute_forward_kinematics(frame, q) for frame in goal}
        if distance > 1e-12:
            alpha = float((actual[primary][0] - np.asarray(start[primary].position))
                          @ translations[primary]) / (distance * distance)
            progress_tolerance = position_tolerance / distance
        else:
            qa, qb, angle = arcs[primary]
            if angle > 1e-7:
                # Recover progress on the shortest quaternion great circle.
                rotation = solver.rotation_error(actual[primary][1] @ solver.quaternion_rotation(qa).T)
                # The rotation-log axis is ambiguous at pi. Its magnitude is
                # not; the full pose check below still rejects a wrong axis
                # or a traversal in the opposite direction.
                alpha = float(np.linalg.norm(rotation)) / (2 * angle)
                progress_tolerance = rotation_tolerance / (2 * angle)
            else:
                alpha, progress_tolerance = 0.0, 1.0
        if alpha < previous - progress_tolerance:
            return False
        alpha = min(1.0, max(0.0, alpha))
        previous = max(previous, alpha)
        expected = interpolated_targets(start, goal, alpha, np)
        for frame, (position, quaternion) in expected.items():
            p, r = actual[frame]
            if (float(np.linalg.norm(p - position)) > position_tolerance
                    or float(np.linalg.norm(solver.rotation_error(solver.quaternion_rotation(quaternion) @ r.T)))
                    > rotation_tolerance):
                return False
    return True
