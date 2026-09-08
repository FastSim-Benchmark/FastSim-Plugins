"""Explicit SI constraints and immutable sampled reference trajectories."""

from __future__ import annotations

import math
from dataclasses import dataclass


class TrajectoryError(ValueError):
    """A trajectory cannot satisfy its declared input or computational budget."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(f"{code}: {message}")


def finite(value: object, label: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise TrajectoryError("INVALID_INPUT", f"{label} must be finite")
    try:
        number = float(value)
    except OverflowError as error:
        raise TrajectoryError("INVALID_INPUT", f"{label} is not representable") from error
    if not math.isfinite(number):
        raise TrajectoryError("INVALID_INPUT", f"{label} must be finite")
    if positive and value <= 0:
        raise TrajectoryError("INVALID_INPUT", f"{label} must be positive")
    return number


@dataclass(frozen=True, slots=True)
class JointLimits:
    joint_id: str
    position_unit: str
    max_velocity: float
    max_acceleration: float
    max_jerk: float
    min_position: float | None = None
    max_position: float | None = None

    def __post_init__(self) -> None:
        if type(self.joint_id) is not str or not self.joint_id.strip():
            raise TrajectoryError("INVALID_INPUT", "joint_id must be nonempty")
        if type(self.position_unit) is not str or self.position_unit not in ("m", "rad"):
            raise TrajectoryError("INVALID_INPUT", "position_unit must be m or rad")
        for name in ("max_velocity", "max_acceleration", "max_jerk"):
            finite(getattr(self, name), name, positive=True)
        for name in ("min_position", "max_position"):
            if getattr(self, name) is not None:
                finite(getattr(self, name), name)
        if self.min_position is not None and self.max_position is not None and self.min_position > self.max_position:
            raise TrajectoryError("INVALID_INPUT", "joint position interval is reversed")


@dataclass(frozen=True, slots=True)
class TrajectoryRequest:
    """An unwrapped joint polyline, stationary endpoints, and a fixed sample grid.

    Limits are symmetric magnitudes; unbounded position axes use None. Physical
    torque/effort feasibility is not inferred from these kinematic constraints.
    """

    waypoints: tuple[tuple[float, ...], ...]
    limits: tuple[JointLimits, ...]
    sample_period_s: float
    max_duration_s: float
    minimum_duration_s: float = 0.0
    max_samples: int = 4096

    def __post_init__(self) -> None:
        if type(self.limits) is not tuple or not 1 <= len(self.limits) <= 128:
            raise TrajectoryError("INVALID_INPUT", "limits must contain 1..128 ordered joints")
        if any(type(item) is not JointLimits for item in self.limits):
            raise TrajectoryError("INVALID_INPUT", "limits must contain JointLimits")
        if len({item.joint_id for item in self.limits}) != len(self.limits):
            raise TrajectoryError("INVALID_INPUT", "joint IDs must be unique")
        if type(self.waypoints) is not tuple or not 1 <= len(self.waypoints) <= 4096:
            raise TrajectoryError("INVALID_INPUT", "waypoints must contain 1..4096 points")
        for point in self.waypoints:
            if type(point) is not tuple or len(point) != len(self.limits):
                raise TrajectoryError("INVALID_INPUT", "waypoint axes do not match limits")
            for position, limit in zip(point, self.limits, strict=True):
                finite(position, "position")
                if (limit.min_position is not None and position < limit.min_position) or (
                    limit.max_position is not None and position > limit.max_position
                ):
                    raise TrajectoryError("POSITION_LIMIT", f"waypoint exceeds {limit.joint_id!r} position limits")
        finite(self.sample_period_s, "sample_period_s", positive=True)
        finite(self.max_duration_s, "max_duration_s", positive=True)
        finite(self.minimum_duration_s, "minimum_duration_s")
        if not 0 <= self.minimum_duration_s <= self.max_duration_s:
            raise TrajectoryError("INVALID_INPUT", "minimum duration is outside the duration budget")
        if type(self.max_samples) is not int or not 2 <= self.max_samples <= 65536:
            raise TrajectoryError("INVALID_INPUT", "max_samples must be in [2, 65536]")


@dataclass(frozen=True, slots=True)
class TimedTrajectory:
    joint_ids: tuple[str, ...]
    position_units: tuple[str, ...]
    times_s: tuple[float, ...]
    positions: tuple[tuple[float, ...], ...]
    velocities: tuple[tuple[float, ...], ...]
    accelerations: tuple[tuple[float, ...], ...]
    stop_indices: tuple[int, ...]
    backend: str = "ruckig-scalar-polyline/1"

    @property
    def duration_s(self) -> float:
        return self.times_s[-1]
