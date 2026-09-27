from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import fields
from numbers import Real
from threading import RLock
from typing import Any

from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation.bindings import load_fastsim_navigation
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation.config import FastSimNavigationConfig
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.navigation.types import (
    CircleFootprint,
    MultiPolygonFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationError,
    NavigationErrorCode,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanRequest,
    NavigationPose2D,
    NavigationSegment,
    PolygonFootprint,
)

BindingsLoader = Callable[[], Result[Any, NavigationError]]
CellsFactory = Callable[[tuple[tuple[int, ...], ...]], Any]


def _numpy_cells(cells: tuple[tuple[int, ...], ...]) -> Any:
    import numpy as np

    return np.asarray(cells, dtype=np.uint8)


def _error(
    code: NavigationErrorCode,
    message: str,
    *,
    status: str | None = None,
    diagnostics: dict[str, Any] | None = None,
) -> Err[NavigationError]:
    return Err(NavigationError(code, message, status, diagnostics or {}))


def _finite_number(value: object) -> bool:
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _validate_config(config: FastSimNavigationConfig) -> NavigationError | None:
    positive = {
        "collision_check_step": config.collision_check_step,
        "path_output_spacing": config.path_output_spacing,
        "max_planning_time_seconds": config.max_planning_time_seconds,
        "analytic_expansion_ratio": config.analytic_expansion_ratio,
        "analytic_expansion_max_length": config.analytic_expansion_max_length,
        "smoother_tolerance": config.smoother_tolerance,
    }
    if not config.allow_in_place_rotation:
        positive["minimum_turning_radius"] = config.minimum_turning_radius
    if any(not _finite_number(value) or value <= 0 for value in positive.values()):
        return NavigationError(
            NavigationErrorCode.INVALID_CONFIG,
            "positive planner settings must be finite and greater than zero",
        )
    non_negative = (
        config.position_tolerance,
        config.yaw_tolerance,
        config.cost_penalty,
        config.non_straight_penalty,
        config.reverse_penalty,
        config.direction_switch_penalty,
        config.steering_change_penalty,
        config.retrospective_penalty,
        config.smoother_weight_data,
        config.smoother_weight_smooth,
    )
    if any(not _finite_number(value) or value < 0 for value in non_negative):
        return NavigationError(
            NavigationErrorCode.INVALID_CONFIG,
            "planner penalties, tolerances, and smoother weights must be finite and non-negative",
        )
    integer_settings = (
        config.angle_bins,
        config.max_expanded_nodes,
        config.terminal_check_interval,
        config.smoother_max_iterations,
    )
    if (
        any(not isinstance(value, int) or isinstance(value, bool) for value in integer_settings)
        or config.angle_bins < 8
        or min(integer_settings[1:]) < 1
        or not isinstance(config.analytic_expansion_max_cost, int)
        or isinstance(config.analytic_expansion_max_cost, bool)
        or not 0 <= config.analytic_expansion_max_cost <= 255
    ):
        return NavigationError(
            NavigationErrorCode.INVALID_CONFIG,
            "planner integer settings are outside their supported ranges",
        )
    return None


def _validate_costmap(costmap: NavigationCostmap) -> NavigationError | None:
    rows = costmap.cells
    if (
        not isinstance(costmap.frame_id, FrameId)
        or not isinstance(rows, tuple)
        or not rows
        or any(not isinstance(row, tuple) for row in rows)
        or not rows[0]
        or any(len(row) != len(rows[0]) for row in rows)
    ):
        return NavigationError(
            NavigationErrorCode.INVALID_REQUEST,
            "costmap cells must be a non-empty rectangular grid",
        )
    if any(
        not isinstance(value, int)
        or isinstance(value, bool)
        or not 0 <= value <= 255
        for row in rows
        for value in row
    ):
        return NavigationError(
            NavigationErrorCode.INVALID_REQUEST,
            "costmap cells must contain integer values from 0 through 255",
        )
    values = (costmap.resolution, costmap.origin_x, costmap.origin_y)
    if any(not _finite_number(value) for value in values) or costmap.resolution <= 0:
        return NavigationError(
            NavigationErrorCode.INVALID_REQUEST,
            "costmap resolution must be positive and map geometry must be finite",
        )
    if (
        not isinstance(costmap.revision, int)
        or isinstance(costmap.revision, bool)
        or costmap.revision < 0
    ):
        return NavigationError(
            NavigationErrorCode.INVALID_REQUEST,
            "costmap revision must be non-negative",
        )
    return None


def _validate_polygon(points: tuple[tuple[float, float], ...]) -> bool:
    if (
        not isinstance(points, tuple)
        or len(points) < 3
        or any(
            not isinstance(point, tuple)
            or len(point) != 2
            or any(not _finite_number(value) for value in point)
            for point in points
        )
        or len(set(points)) != len(points)
    ):
        return False
    twice_area = sum(
        x1 * y2 - x2 * y1
        for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1], strict=False)
    )
    return abs(twice_area) > 1e-12


def _valid_footprint(footprint: object) -> bool:
    if isinstance(footprint, CircleFootprint):
        valid = _finite_number(footprint.radius) and footprint.radius > 0
    elif isinstance(footprint, PolygonFootprint):
        valid = _validate_polygon(footprint.points)
    elif isinstance(footprint, MultiPolygonFootprint):
        valid = bool(footprint.polygons) and all(
            _validate_polygon(polygon) for polygon in footprint.polygons
        )
    else:
        return False
    return (
        valid
        and isinstance(footprint.revision, int)
        and not isinstance(footprint.revision, bool)
        and footprint.revision >= 0
    )


class FastSimNavigationBackend:
    descriptor = SolverDescriptor(
        backend_id="fastsim_navigation",
        backend_version="0.1",
        capabilities=frozenset(
            {
                Capability.NAVIGATION_PATH_PLANNING,
                Capability.NAVIGATION_PATH_VALIDATION,
            }
        ),
        thread_safe=False,
    )

    def __init__(
        self,
        config: FastSimNavigationConfig,
        *,
        bindings_loader: BindingsLoader = load_fastsim_navigation,
        cells_factory: CellsFactory = _numpy_cells,
    ) -> None:
        self.config = config
        self._bindings_loader = bindings_loader
        self._cells_factory = cells_factory
        self._bindings: Any | None = None
        self._costmap: NavigationCostmap | None = None
        self._planner: Any | None = None
        self._token: Any | None = None
        self._built = False
        self._closed = False
        self._planning = False
        self._lock = RLock()

    @classmethod
    def from_profiles(cls, configs: tuple[FastSimNavigationConfig, ...]) -> FastSimNavigationBackend:
        if not configs:
            raise ValueError("navigation requires at least one profile")
        for config in configs:
            error = _validate_config(config)
            if error is not None:
                raise ValueError(error.message)
        return cls(configs[0])

    def activate_profile(self, config: object) -> None:
        with self._lock:
            if self._closed or self._planning:
                raise RuntimeError("cannot configure a closed or active navigation solver")
            if not isinstance(config, FastSimNavigationConfig):
                raise TypeError("navigation profile requires FastSimNavigationConfig")
            error = _validate_config(config)
            if error is not None:
                raise ValueError(error.message)
            self.config = config

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def build(self) -> Result[None, NavigationError]:
        with self._lock:
            if self._closed:
                return _error(NavigationErrorCode.CLOSED, "backend is closed")
            if self._built:
                return Ok(None)
            if not isinstance(self.config, FastSimNavigationConfig):
                return _error(
                    NavigationErrorCode.INVALID_CONFIG,
                    "config must be a FastSimNavigationConfig",
                )
            config_error = _validate_config(self.config)
            if config_error is not None:
                return Err(config_error)
            match self._bindings_loader():
                case Err(error):
                    return Err(error)
                case Ok(bindings):
                    self._bindings = bindings
            try:
                self._token = bindings.CancellationToken()
                # Create the native planner/stream during session preparation.
                # The first coherent Mission context supplies the actual grid.
                empty = bindings.Costmap(self._cells_factory(((0, 0), (0, 0))), 1.0, 0.0, 0.0)
                self._planner = bindings.HybridAStar(empty)
            except Exception as error:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "failed to initialize fastsim-navigation",
                    diagnostics={"exception_type": type(error).__name__},
                )
            self._built = True
            return Ok(None)

    def rebuild(
        self, config: FastSimNavigationConfig | None = None
    ) -> Result[None, NavigationError]:
        with self._lock:
            if self._closed:
                return _error(NavigationErrorCode.CLOSED, "backend is closed")
            if self._planning:
                return _error(NavigationErrorCode.BUSY, "planning is in progress")
            if config is not None:
                self.config = config
            self._bindings = None
            self._costmap = None
            self._planner = None
            self._token = None
            self._built = False
        return self.build()

    def update_costmap(
        self, costmap: NavigationCostmap
    ) -> Result[None, NavigationError]:
        with self._lock:
            state_error = self._state_error()
            if state_error is not None:
                return Err(state_error)
            if self._planning:
                return _error(NavigationErrorCode.BUSY, "planning is in progress")
            if not isinstance(costmap, NavigationCostmap):
                return _error(
                    NavigationErrorCode.INVALID_REQUEST,
                    "costmap must be a NavigationCostmap",
                )
            validation_error = _validate_costmap(costmap)
            if validation_error is not None:
                return Err(validation_error)
            bindings = self._bindings
            if bindings is None:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "native bindings were lost after build",
                )
            current = self._costmap
            if current is not None and self._planner is not None and (
                current.frame_id == costmap.frame_id
                and current.resolution == costmap.resolution
                and current.origin_x == costmap.origin_x and current.origin_y == costmap.origin_y
                and current.cells == costmap.cells
            ):
                # Advance request evidence without reallocating an identical map/planner.
                self._costmap = costmap
                return Ok(None)
            try:
                cells = self._cells_factory(costmap.cells)
                native_costmap = bindings.Costmap(
                    cells,
                    costmap.resolution,
                    costmap.origin_x,
                    costmap.origin_y,
                )
                planner = self._planner
                if planner is None:
                    planner = bindings.HybridAStar(native_costmap)
                else:
                    planner.update_costmap(native_costmap)
            except Exception as error:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "failed to update the native navigation costmap",
                    diagnostics={"exception_type": type(error).__name__},
                )
            self._costmap = costmap
            self._planner = planner
            return Ok(None)

    def validate_path(
        self,
        request: NavigationPathValidationRequest,
    ) -> Result[NavigationPathValidationResult, NavigationError]:
        with self._lock:
            state_error = self._state_error()
            if state_error is not None:
                return Err(state_error)
            if self._planning:
                return _error(NavigationErrorCode.BUSY, "planning is in progress")
            validation_error = self._validate_path_validation_request(request)
            if validation_error is not None:
                return Err(validation_error)
            bindings = self._bindings
            if bindings is None:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "native bindings were lost after build",
                )
            try:
                cells = self._cells_factory(request.costmap.cells)
                native_costmap = bindings.Costmap(
                    cells,
                    request.costmap.resolution,
                    request.costmap.origin_x,
                    request.costmap.origin_y,
                )
                checker = bindings.CollisionChecker(
                    native_costmap,
                    self.config.allow_unknown,
                )
                native_result = checker.validate_path(
                    tuple(bindings.Pose2D(pose.x, pose.y, pose.yaw) for pose in request.poses),
                    self._native_footprint(request.footprint),
                    self.config.collision_check_step,
                )
            except ValueError as error:
                return _error(
                    NavigationErrorCode.INVALID_REQUEST,
                    f"native path validation rejected the request: {error}",
                    diagnostics={"exception_type": type(error).__name__},
                )
            except Exception as error:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "fastsim-navigation path validation failed",
                    diagnostics={"exception_type": type(error).__name__},
                )
            collision = getattr(native_result, "collision", None)
            outside_map = getattr(native_result, "outside_map", None)
            max_cost = getattr(native_result, "max_cost", None)
            if (
                not isinstance(collision, bool)
                or not isinstance(outside_map, bool)
                or not isinstance(max_cost, int)
                or isinstance(max_cost, bool)
                or not 0 <= max_cost <= 255
            ):
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "fastsim-navigation returned an invalid path-validation result",
                )
            return Ok(
                NavigationPathValidationResult(
                    collision=collision,
                    outside_map=outside_map,
                    max_cost=max_cost,
                    map_revision=request.costmap.revision,
                )
            )

    def plan_path(
        self, request: NavigationPlanRequest
    ) -> Result[NavigationPath, NavigationError]:
        with self._lock:
            state_error = self._state_error()
            if state_error is not None:
                return Err(state_error)
            if self._planner is None or self._costmap is None:
                return _error(
                    NavigationErrorCode.INVALID_REQUEST,
                    "update_costmap() must be called before plan_path()",
                )
            if self._planning:
                return _error(NavigationErrorCode.BUSY, "planning is in progress")
            token = self._token
            if token is None:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "native cancellation token was lost after build",
                )
            validation_error = self._validate_request(request)
            if validation_error is not None:
                return Err(validation_error)
            try:
                native_request = self._native_request(request)
                native_config = self._native_config()
                token.reset()
            except Exception as error:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "failed to convert the navigation request",
                    diagnostics={"exception_type": type(error).__name__},
                )
            planner = self._planner
            expected_map = self._costmap
            self._planning = True

        try:
            native_result = planner.plan(native_request, native_config, token)
        except Exception as error:
            return _error(
                NavigationErrorCode.BACKEND_FAILURE,
                "fastsim-navigation planning failed",
                diagnostics={"exception_type": type(error).__name__},
            )
        finally:
            with self._lock:
                self._planning = False

        with self._lock:
            if self._costmap is not expected_map:
                return _error(
                    NavigationErrorCode.STALE_MAP,
                    "costmap changed while planning",
                )
            return self._convert_result(native_result, request, expected_map)

    def cancel(self) -> Result[None, NavigationError]:
        with self._lock:
            state_error = self._state_error()
            if state_error is not None:
                return Err(state_error)
            token = self._token
            if token is None:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "native cancellation token was lost after build",
                )
            try:
                token.cancel()
            except Exception as error:
                return _error(
                    NavigationErrorCode.BACKEND_FAILURE,
                    "failed to cancel navigation planning",
                    diagnostics={"exception_type": type(error).__name__},
                )
            return Ok(None)

    def close(self) -> Result[None, NavigationError]:
        with self._lock:
            if self._closed:
                return Ok(None)
            if self._token is not None and self._planning:
                try:
                    self._token.cancel()
                except Exception as error:
                    return _error(
                        NavigationErrorCode.BACKEND_FAILURE,
                        "failed to stop active navigation planning",
                        diagnostics={"exception_type": type(error).__name__},
                    )
            self._planner = None
            self._costmap = None
            self._bindings = None
            self._token = None
            self._built = False
            self._closed = True
            return Ok(None)

    def _state_error(self) -> NavigationError | None:
        if self._closed:
            return NavigationError(NavigationErrorCode.CLOSED, "backend is closed")
        if not self._built:
            return NavigationError(
                NavigationErrorCode.NOT_BUILT,
                "build() must be called before using the backend",
            )
        return None

    def _validate_path_validation_request(
        self,
        request: NavigationPathValidationRequest,
    ) -> NavigationError | None:
        if not isinstance(request, NavigationPathValidationRequest):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "request must be a NavigationPathValidationRequest",
            )
        if not isinstance(request.costmap, NavigationCostmap):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "costmap must be a NavigationCostmap",
            )
        costmap_error = _validate_costmap(request.costmap)
        if costmap_error is not None:
            return costmap_error
        if (
            not isinstance(request.poses, tuple)
            or not request.poses
            or any(not isinstance(pose, NavigationPose2D) for pose in request.poses)
        ):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "path poses must be a non-empty tuple of NavigationPose2D values",
            )
        if any(pose.frame_id != request.costmap.frame_id for pose in request.poses):
            return NavigationError(
                NavigationErrorCode.FRAME_MISMATCH,
                "path poses and costmap must use the same frame",
            )
        if any(
            not _finite_number(value)
            for pose in request.poses
            for value in (pose.x, pose.y, pose.yaw)
        ):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "path pose values must be finite",
            )
        if not _valid_footprint(request.footprint):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "footprint geometry and revision are invalid",
            )
        return None

    def _validate_request(
        self, request: NavigationPlanRequest
    ) -> NavigationError | None:
        if not isinstance(request, NavigationPlanRequest):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "request must be a NavigationPlanRequest",
            )
        if not isinstance(request.start, NavigationPose2D) or not isinstance(
            request.goal, NavigationPose2D
        ):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "start and goal must be NavigationPose2D values",
            )
        if (type(request.goals) is not tuple or len(request.goals) > 256
                or any(not isinstance(goal, NavigationPose2D) for goal in request.goals)):
            return NavigationError(NavigationErrorCode.INVALID_REQUEST, "goals require up to 256 framed poses")
        costmap = self._costmap
        if costmap is None:
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "update_costmap() must be called before validating a request",
            )
        if (
            request.start.frame_id != request.goal.frame_id
            or request.start.frame_id != costmap.frame_id
            or any(goal.frame_id != costmap.frame_id for goal in request.candidates)
        ):
            return NavigationError(
                NavigationErrorCode.FRAME_MISMATCH,
                "start, goal, and costmap must use the same frame",
            )
        pose_values = (
            request.start.x,
            request.start.y,
            request.start.yaw,
            request.goal.x,
            request.goal.y,
            request.goal.yaw,
        )
        if any(not _finite_number(value) for value in (*pose_values, *(
                value for goal in request.candidates for value in (goal.x, goal.y, goal.yaw)))):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "start and goal values must be finite",
            )
        if (
            not isinstance(request.robot_revision, int)
            or isinstance(request.robot_revision, bool)
            or not isinstance(request.goal_revision, int)
            or isinstance(request.goal_revision, bool)
            or request.robot_revision < 0
            or request.goal_revision < 0
        ):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "request revisions must be non-negative",
            )
        if not _valid_footprint(request.footprint):
            return NavigationError(
                NavigationErrorCode.INVALID_REQUEST,
                "footprint geometry and revision are invalid",
            )
        if request.goals and not hasattr(self._required_bindings().PlanRequest(), "goals"):
            return NavigationError(
                NavigationErrorCode.DEPENDENCY_UNAVAILABLE,
                "navigation GoalSet requires native PlanRequest.goals; rebuild fastsim-navigation",
            )
        return None

    def _native_request(self, request: NavigationPlanRequest) -> Any:
        bindings = self._required_bindings()
        costmap = self._costmap
        if costmap is None:
            raise RuntimeError("native request requires an installed costmap")
        native = bindings.PlanRequest()
        native.start = bindings.Pose2D(
            request.start.x, request.start.y, request.start.yaw
        )
        native.goal = bindings.Pose2D(
            request.goal.x, request.goal.y, request.goal.yaw
        )
        if request.goals:
            if not hasattr(native, "goals"):
                raise RuntimeError("navigation GoalSet requires native PlanRequest.goals; rebuild fastsim-navigation")
            native.goals = [bindings.Pose2D(goal.x, goal.y, goal.yaw) for goal in request.goals]
        native.footprint = self._native_footprint(request.footprint)
        if request.yaw_bounds is not None:
            if not hasattr(native, "yaw_bounds"):
                raise RuntimeError("bounded yaw requires native PlanRequest.yaw_bounds; rebuild fastsim-navigation")
            native.yaw_bounds = request.yaw_bounds
        native.map_revision = costmap.revision
        native.robot_revision = request.robot_revision
        native.goal_revision = request.goal_revision
        return native

    def _native_footprint(self, footprint: object) -> Any:
        bindings = self._required_bindings()
        if isinstance(footprint, CircleFootprint):
            return bindings.CircleFootprint(footprint.radius)
        if isinstance(footprint, PolygonFootprint):
            return self._native_polygon(footprint.points)
        if isinstance(footprint, MultiPolygonFootprint):
            return bindings.MultiPolygonFootprint(
                tuple(self._native_polygon(polygon) for polygon in footprint.polygons)
            )
        raise TypeError("unsupported navigation footprint")

    def _native_polygon(self, points: tuple[tuple[float, float], ...]) -> Any:
        bindings = self._required_bindings()
        return bindings.PolygonFootprint(
            tuple(bindings.Point2D(x, y) for x, y in points)
        )

    def _native_config(self) -> Any:
        native = self._required_bindings().PlannerConfig()
        for config_field in fields(self.config):
            setattr(native, config_field.name, getattr(self.config, config_field.name))
        return native

    def _required_bindings(self) -> Any:
        bindings = self._bindings
        if bindings is None:
            raise RuntimeError("native navigation bindings are not available")
        return bindings

    def _convert_result(
        self,
        result: Any,
        request: NavigationPlanRequest,
        costmap: NavigationCostmap,
    ) -> Result[NavigationPath, NavigationError]:
        status = str(getattr(result.status, "name", result.status))
        diagnostics = self._diagnostics(result)
        if status != "SUCCESS":
            code = {
                "NO_PATH": NavigationErrorCode.NO_PATH,
                "START_IN_COLLISION": NavigationErrorCode.NO_PATH,
                "GOAL_IN_COLLISION": NavigationErrorCode.NO_PATH,
                "TIMEOUT": NavigationErrorCode.TIMEOUT,
                "CANCELLED": NavigationErrorCode.CANCELLED,
                "INVALID_REQUEST": NavigationErrorCode.INVALID_REQUEST,
                "START_OUT_OF_BOUNDS": NavigationErrorCode.INVALID_REQUEST,
                "GOAL_OUT_OF_BOUNDS": NavigationErrorCode.INVALID_REQUEST,
            }.get(status, NavigationErrorCode.BACKEND_FAILURE)
            return _error(
                code,
                str(getattr(result, "message", status)),
                status=status,
                diagnostics=diagnostics,
            )
        revisions = (
            int(result.map_revision),
            int(result.robot_revision),
            int(result.goal_revision),
        )
        expected = (costmap.revision, request.robot_revision, request.goal_revision)
        if revisions != expected:
            return _error(
                NavigationErrorCode.STALE_MAP,
                "fastsim-navigation returned stale revisions",
                status=status,
                diagnostics=diagnostics,
            )
        try:
            raw_poses = getattr(result, "path_array", None)
            if raw_poses is None:
                raw_poses = result.path
            raw_directions = getattr(result, "directions_array", None)
            if raw_directions is None:
                raw_directions = result.directions
            poses = tuple(
                NavigationPose2D(
                    costmap.frame_id,
                    float(row[0]),
                    float(row[1]),
                    float(row[2]),
                )
                for row in raw_poses
            )
            directions = tuple(
                NavigationDirection(int(value)) for value in raw_directions
            )
            if any(not hasattr(segment, "control_points") for segment in result.segments):
                return _error(
                    NavigationErrorCode.DEPENDENCY_UNAVAILABLE,
                    "rebuild fastsim-navigation >=0.1.7 with continuous-path geometry support",
                    diagnostics=diagnostics,
                )
            segments = tuple(
                NavigationSegment(
                    NavigationPose2D(costmap.frame_id, float(segment.start.x), float(segment.start.y),
                                     float(segment.start.yaw)),
                    float(segment.length), float(segment.curvature), float(segment.rotation),
                    int(segment.sample_count),
                    tuple((float(p.x), float(p.y)) for p in segment.control_points),
                )
                for segment in result.segments
            )
        except Exception as error:
            return _error(
                NavigationErrorCode.BACKEND_FAILURE,
                "fastsim-navigation returned an invalid path",
                status=status,
                diagnostics={**diagnostics, "exception_type": type(error).__name__},
            )
        if (not poses or len(poses) != len(directions)
                or sum(segment.sample_count for segment in segments) != len(poses) - 1):
            return _error(
                NavigationErrorCode.BACKEND_FAILURE,
                "fastsim-navigation returned a missing or misaligned path",
                status=status,
                diagnostics=diagnostics,
            )
        goal_index = getattr(result, "goal_index", None if request.goals else 0)
        if type(goal_index) is not int or not 0 <= goal_index < len(request.candidates):
            return _error(NavigationErrorCode.BACKEND_FAILURE, "navigation returned an invalid goal_index")
        goal = request.candidates[goal_index]
        end = poses[-1]
        if (any(not math.isfinite(v) for pose in poses for v in (pose.x, pose.y, pose.yaw))
                or math.hypot(end.x - goal.x, end.y - goal.y) > 1e-6
                or abs(math.atan2(math.sin(end.yaw - goal.yaw), math.cos(end.yaw - goal.yaw))) > 1e-6):
            return _error(NavigationErrorCode.BACKEND_FAILURE, "navigation path does not reach its selected goal")
        return Ok(
            NavigationPath(
                poses=poses,
                directions=directions,
                map_revision=revisions[0],
                robot_revision=revisions[1],
                goal_revision=revisions[2],
                diagnostics=diagnostics,
                segments=segments,
                goal_index=goal_index,
            )
        )

    @staticmethod
    def _diagnostics(result: Any) -> dict[str, Any]:
        native = getattr(result, "diagnostics", None)
        names = (
            "obstacle_heuristic_cache_hit",
            "total_time_ms",
            "search_time_ms",
            "obstacle_heuristic_time_ms",
            "kinematic_heuristic_time_ms",
            "collision_check_time_ms",
            "analytic_expansion_time_ms",
            "smoothing_time_ms",
            "expanded_nodes",
            "generated_nodes",
            "collision_checks",
            "path_length",
            "reverse_count",
            "direction_switch_count",
            "in_place_rotation_count",
            "continuity_blends",
            "continuity_stops",
            "continuity_collision_rejections",
            "continuity_geometry_rejections",
            "continuity_budget_exhausted",

        )
        return {
            name: getattr(native, name)
            for name in names
            if native is not None and hasattr(native, name)
        }
