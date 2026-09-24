from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import IntEnum, StrEnum
from types import MappingProxyType
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionPolicy
from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import JointCommand, JointState, Pose


class NavigationDirection(IntEnum):
    REVERSE = -1
    ROTATION = 0
    FORWARD = 1


class NavigationErrorCode(StrEnum):
    INVALID_CONFIG = "invalid_config"
    DEPENDENCY_UNAVAILABLE = "dependency_unavailable"
    NOT_BUILT = "not_built"
    CLOSED = "closed"
    BUSY = "busy"
    FRAME_MISMATCH = "frame_mismatch"
    STALE_MAP = "stale_map"
    INVALID_REQUEST = "invalid_request"
    NO_PATH = "no_path"
    TIMEOUT = "timeout"
    CANCELLED = "cancelled"
    BACKEND_FAILURE = "backend_failure"


@dataclass(frozen=True, slots=True)
class NavigationError:
    code: NavigationErrorCode
    message: str
    backend_status: str | None = None
    diagnostics: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))


@dataclass(frozen=True, slots=True)
class NavigationPose2D:
    frame_id: FrameId
    x: float
    y: float
    yaw: float


@dataclass(frozen=True, slots=True)
class NavigationCostmap:
    frame_id: FrameId
    cells: tuple[tuple[int, ...], ...]
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0
    revision: int = 0


@dataclass(frozen=True, slots=True)
class NavigationPlanningContext:
    """One complete Task-pushed navigation planning context."""

    revision: int
    costmap: NavigationCostmap

    def __post_init__(self) -> None:
        revision = int(self.revision)
        if revision < 0:
            raise ValueError("navigation context revision must be non-negative")
        if not isinstance(self.costmap, NavigationCostmap):
            raise TypeError("costmap must be a NavigationCostmap")
        object.__setattr__(self, "revision", revision)


@dataclass(frozen=True, slots=True)
class CircleFootprint:
    radius: float
    revision: int = 0


@dataclass(frozen=True, slots=True)
class PolygonFootprint:
    points: tuple[tuple[float, float], ...]
    revision: int = 0


@dataclass(frozen=True, slots=True)
class MultiPolygonFootprint:
    polygons: tuple[tuple[tuple[float, float], ...], ...]
    revision: int = 0


NavigationFootprint = CircleFootprint | PolygonFootprint | MultiPolygonFootprint


@dataclass(frozen=True, slots=True)
class NavigationPathValidationRequest:
    """Validate one framed path against a standalone navigation costmap."""

    costmap: NavigationCostmap
    poses: tuple[NavigationPose2D, ...]
    footprint: NavigationFootprint


@dataclass(frozen=True, slots=True)
class NavigationPathValidationResult:
    collision: bool
    outside_map: bool
    max_cost: int
    map_revision: int

    def __post_init__(self) -> None:
        if type(self.collision) is not bool or type(self.outside_map) is not bool:
            raise TypeError("path-validation collision flags must be exact booleans")
        if type(self.max_cost) is not int or not 0 <= self.max_cost <= 255:
            raise ValueError("path-validation max_cost must be an integer from 0 through 255")
        if type(self.map_revision) is not int or self.map_revision < 0:
            raise ValueError("path-validation map revision must be a non-negative integer")


@dataclass(frozen=True, slots=True)
class NavigationPlanRequest:
    start: NavigationPose2D
    goal: NavigationPose2D
    footprint: NavigationFootprint
    robot_revision: int = 0
    goal_revision: int = 0
    goals: tuple[NavigationPose2D, ...] = ()
    yaw_bounds: tuple[float, float] | None = None

    def __post_init__(self) -> None:
        if self.yaw_bounds is not None:
            bounds = self.yaw_bounds
            if (type(bounds) is not tuple or len(bounds) != 2
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) or math.isnan(v) for v in bounds)
                    or not bounds[0] <= self.start.yaw <= bounds[1]):
                raise ValueError("navigation yaw bounds must be ordered and contain start yaw")

    @property
    def candidates(self) -> tuple[NavigationPose2D, ...]:
        return self.goals or (self.goal,)


@dataclass(frozen=True, slots=True)
class NavigationSegment:
    start: NavigationPose2D
    length: float
    curvature: float
    rotation: float
    sample_count: int
    control_points: tuple[tuple[float, float], ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.start, NavigationPose2D) or not all(
            math.isfinite(value) for value in (
                self.start.x, self.start.y, self.start.yaw, self.length, self.curvature, self.rotation,
            )
        ):
            raise ValueError("navigation segment geometry must be finite")
        if type(self.control_points) is not tuple or (self.control_points and (
            len(self.control_points) != 8 or self.rotation or self.curvature or not self.length
            or any(type(p) is not tuple or len(p) != 2 or not all(math.isfinite(v) for v in p)
                   for p in self.control_points)
        )):
            raise ValueError("navigation Bezier segment requires eight finite Cartesian control points")
        if type(self.sample_count) is not int or not 1 <= self.sample_count <= 65536:
            raise ValueError("navigation segment requires a bounded positive sample count")
        if (self.rotation and (self.length or self.curvature)) or (not self.rotation and not self.length):
            raise ValueError("navigation segment must translate or rotate exclusively")


@dataclass(frozen=True, slots=True)
class NavigationPath:
    poses: tuple[NavigationPose2D, ...]
    directions: tuple[NavigationDirection, ...]
    map_revision: int
    robot_revision: int
    goal_revision: int
    diagnostics: Mapping[str, Any] = field(default_factory=dict)
    segments: tuple[NavigationSegment, ...] = ()
    goal_index: int = 0

    def __post_init__(self) -> None:
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))


@dataclass(frozen=True, slots=True)
class NavigationMpcStartRequest:
    path: tuple[Pose, ...]
    current_state: JointState
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)

    def __post_init__(self) -> None:
        path = tuple(self.path)
        if not path:
            raise ValueError("navigation MPC path must be non-empty")
        if any(pose.frame_id != self.current_state.frame_id for pose in path):
            raise FrameMismatchError("navigation path and state must use the same frame")
        object.__setattr__(self, "path", path)


@dataclass(frozen=True, slots=True)
class NavigationMpcStepRequest:
    current_state: JointState


@dataclass(frozen=True, slots=True)
class NavigationMpcStepResult:
    feasible: bool
    command: JointCommand | None
    diagnostics: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.feasible and self.command is None:
            raise ValueError("a feasible MPC step requires a command")
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))
