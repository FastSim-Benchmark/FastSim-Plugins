"""A bounded native connector from an exact measured start to legal commands."""
from __future__ import annotations

import math
from typing import Any

from .segmented_trajectory import SegmentedLulaTrajectory

# Matches the existing exact captured-start admission envelope, not target bounds.
START_OBSERVATION_TOLERANCE = 1.0e-5


class CapturedStartTrajectory(SegmentedLulaTrajectory):
    """One recovery interval followed by native segments with stationary joins."""

    def __init__(self, recovery: Any, remainder: Any, start: Any, period: float) -> None:
        rest = list(remainder.segments) if isinstance(remainder, SegmentedLulaTrajectory) else [remainder]
        super().__init__([recovery, *rest], period)
        if self.intervals[0] != 1:
            raise ValueError("captured start recovery must fit one command interval")
        self.measured_start = start.copy()

    def get_joint_targets(self, time: float) -> Any:
        sample = super().get_joint_targets(time)
        if sample is not None and time == 0.0:
            # Preserve measurement bits for exact-start admission, not a spline approximation.
            return self.measured_start.copy(), sample[1]
        return sample


def recovery_start(solver: Any, start: Any, poses: Any, np: Any) -> Any:
    """Solve the same measured tool poses inside hard bounds, without changing holds."""
    bounds = solver.effective_bounds
    excess = max(max(bounds[n][0] - q, q - bounds[n][1], 0.)
                 for n, q in zip(solver.active, start, strict=True))
    if excess == 0.:
        return start
    if excess > START_OBSERVATION_TOLERANCE:
        raise ValueError("captured start exceeds the bounded observation envelope")
    if any(not bounds[n][0] <= start[solver.active.index(n)] <= bounds[n][1]
           for n in solver.held_positions):
        raise ValueError("captured start recovery cannot move a held coordinate")
    recovered, success = solver.compute_multi_frame_inverse_kinematics(
        targets={n: (p.position, p.quaternion) for n, p in poses.items()}, warm_start=start,
        position_tolerance=1.0e-5, orientation_tolerance=1.0e-4,
    )
    if (not success or np.max(np.abs(recovered - start)) > START_OBSERVATION_TOLERANCE
            or any(not bounds[n][0] <= q <= bounds[n][1]
                   for n, q in zip(solver.active, recovered, strict=True))):
        return None
    return recovered


def time_recovery(generator: Any, start: Any, recovered: Any, names: tuple[str, ...],
                  bounds: dict[str, tuple[float, float]], period: float, min_time_span: float,
                  np: Any) -> Any:
    """Time only the measured-start connector; always restore normal generator limits.

    Temporary native bounds describe the actual connector endpoint, not additional
    permissible command targets. Admission must verify the exact first measurement
    and that every following physical command lies inside the unchanged bounds.
    """
    lower = [bounds[n][0] for n in names]
    upper = [bounds[n][1] for n in names]
    try:
        generator.set_c_space_position_limits(np.minimum(lower, start), np.maximum(upper, start))
        # Native acceleration-constrained splines insert free-position knots.
        # Leave room for those knots inside one command period; derivative limits
        # still govern the solve. The normal trajectory's numeric floor is restored.
        generator.set_c_space_trajectory_generator_solver_param("min_time_span", min(min_time_span, period / 4))
        native = generator.compute_c_space_trajectory(np.asarray([start, recovered]))
    finally:
        generator.set_c_space_position_limits(lower, upper)
        generator.set_c_space_trajectory_generator_solver_param("min_time_span", min_time_span)
    if native is None:
        return None
    span = float(native.end_time - native.start_time)
    if not math.isfinite(span) or not 0 < span <= period:
        return None
    for time, expected in ((native.start_time, start), (native.end_time, recovered)):
        sample = native.get_joint_targets(time)
        if sample is None:
            return None
        position, velocity = sample
        acceleration = native.get_joint_accelerations(time)
        arrays = tuple(np.asarray(v, dtype=float).reshape(-1) for v in (position, velocity, acceleration))
        if (any(v.shape != expected.shape or not np.all(np.isfinite(v)) for v in arrays)
                or np.max(np.abs(arrays[0] - expected)) > 1e-10
                or np.max(np.abs(arrays[1])) > 1e-8 or np.max(np.abs(arrays[2])) > 1e-8):
            return None
    return native
