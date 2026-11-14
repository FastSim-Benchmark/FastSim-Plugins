"""Bounded, simulator-free multi-frame rollout with sampled collision validation.

This is a local feasibility check, not a complete path planner or a continuous
collision certificate. Every returned configuration is checked against the full
scene and the numerical solver's explicit self-collision policy.
"""

from __future__ import annotations

import inspect
import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from itertools import combinations, product
from typing import Any

from ..unisolver.wholebody import WholeBodyExecution, WholeBodyProblem


@dataclass(frozen=True, slots=True)
class FramePlanResult:
    success: bool
    status: str
    configurations: tuple[Any, ...]
    steps: int
    max_position_residual_m: float
    max_rotation_residual_rad: float
    completed_segments: int
    duration_s: float
    collision_samples: int


def _aabb_separated(first: Any, second: Any, threshold: float) -> Any:
    """Skip only a strict lower bound beyond the threshold and roundoff guard."""
    import numpy as np

    separated = np.zeros(len(first), dtype=bool)
    valid = [index for index, (a, b) in enumerate(zip(first, second, strict=True))
             if a is not None and b is not None]
    if not valid:
        return separated
    first_low = np.asarray([first[index][0] for index in valid])
    first_high = np.asarray([first[index][1] for index in valid])
    second_low = np.asarray([second[index][0] for index in valid])
    second_high = np.asarray([second[index][1] for index in valid])
    with np.errstate(over="ignore", invalid="ignore"):
        separation = np.maximum(0., np.maximum(first_low-second_high, second_low-first_high))
        lower_bound = np.linalg.norm(separation, axis=1)
    scale = np.maximum([first[index][2] for index in valid], [second[index][2] for index in valid])
    tolerance = 64*np.finfo(float).eps*np.maximum(scale, threshold)
    separated[valid] = np.isfinite(lower_bound) & (lower_bound > threshold+tolerance)
    return separated


class BoundedFramePlanner:
    def __init__(
        self,
        robot: Any,
        execution: WholeBodyExecution | None,
        config: Any,
        *,
        max_steps: int = 600,
        no_progress_steps: int = 60,
        collision_joint_step: float = .01,
        max_collision_samples: int = 100000,
    ) -> None:
        for name, value in (("max_steps", max_steps), ("no_progress_steps", no_progress_steps),
                            ("max_collision_samples", max_collision_samples)):
            if type(value) is not int or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if not math.isfinite(collision_joint_step) or collision_joint_step <= 0:
            raise ValueError("collision_joint_step must be finite and positive")
        self.robot, self.execution, self.config = robot, execution, config
        self.planning_runs = 0
        from .robot_obstacle_window import RobotObstacleWindow

        self.obstacle_window = RobotObstacleWindow()
        self.max_steps, self.no_progress_steps = max_steps, no_progress_steps
        self.collision_joint_step, self.max_collision_samples = collision_joint_step, max_collision_samples
        # CollisionPolicy's public contract considers every pair unless its
        # two frame names are explicitly excluded. Pinocchio's optional pair
        # inventory is not an alternative exclusion policy.
        exclusions = {frozenset(pair) for pair in config.excluded_frame_pairs}
        self.frames = tuple(robot.model.frames[g.parentFrame].name for g in robot.geometry.geometryObjects)
        self.self_pairs = tuple((a, b) for a, b in combinations(range(len(self.frames)), 2)
                                if frozenset((self.frames[a], self.frames[b])) not in exclusions)
        self._geometry_corners: dict[int, Any] = {}
        _register_basic_native_owner(robot)

    def validate_segment(
        self,
        start_q: Any,
        end_q: Any,
        obstacles: tuple[Any, ...],
        held_positions: Mapping[str, float],
        *,
        measured_start: bool = False,
    ) -> str | None:
        """Check a bounded joint-manifold segment without touching the solver.

        Both endpoints and intermediate samples use the same whole-robot
        collision, joint-limit and hold policy as ``plan``. This is sampled
        validation, not a continuous collision certificate. Restore ``start_q``
        on success, rejection and exceptions; do not change planning history.
        ``measured_start`` permits only alignment-tolerance excursions at the
        actual start, with a strictly in-limit endpoint. The raw recovery segment
        must remain inside the smallest joint box enclosing that start and the
        model limits. Actual geometry and the model limits are never clipped.
        Measured held-axis tracking error may use that axis's alignment budget
        only at the start. Its allowance shrinks linearly to the ordinary 1e-6
        hold precision at the endpoint, with every raw sample still checked.
        """
        return self._validate_segment(start_q, end_q, obstacles, held_positions, measured_start=measured_start)

    def _validate_segment(
        self, start_q: Any, end_q: Any, obstacles: tuple[Any, ...], held_positions: Mapping[str, float], *,
        measured_start: bool = False, _collision_check: Callable[..., str | None] | None = None,
    ) -> str | None:
        """The original segment checks, optionally with collision-only point receipts."""
        import numpy as np
        import pinocchio as pin

        start = self.robot.validate_configuration(start_q).copy()
        try:
            if set(held_positions) - set(self.robot.independent):
                raise ValueError("held positions require independent robot joints")
            if any(not math.isfinite(value) for value in held_positions.values()):
                raise ValueError("held positions must be finite")
            end = np.asarray(end_q, dtype=float)
            if (end.shape != (self.robot.model.nq,) or not np.all(np.isfinite(end))
                    or not pin.isNormalized(self.robot.model, end, 1e-6)):
                return "nonfinite_or_invalid_state"
            envelope = None
            held_errors: dict[str, float] | None = None
            if measured_start:
                failed = self.joint_limit_status(end)
                if failed:
                    return failed
                envelope, admission = {}, {}
                values = self.robot.positions(start)
                held_errors = {name: abs(values[name]-value) for name, value in held_positions.items()}
                for name, error in held_errors.items():
                    joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                    tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                                 else self.config.alignment_tolerance_rad)
                    if error > tolerance:
                        return "held_position_mismatch"
                for name in self.robot.independent:
                    joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                    if joint.nq != 1:
                        continue
                    low = float(self.robot.model.lowerPositionLimit[joint.idx_q])
                    high = float(self.robot.model.upperPositionLimit[joint.idx_q])
                    tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                                 else self.config.alignment_tolerance_rad)
                    admission[name] = (low-tolerance, high+tolerance)
                    envelope[name] = (min(low, values[name]), max(high, values[name]))
                failed = self._joint_limit_status(start, admission)
                if failed:
                    return f"measured_start_tolerance:{failed}"
            bounds: dict[int, Any] = {}
            hold_allowances = (None if held_errors is None else
                               {name: error+1e-6 for name, error in held_errors.items()})
            options = {} if _collision_check is None else {"_collision_check": _collision_check}
            failed = self._state_status(start, obstacles, held_positions, bounds, envelope, hold_allowances, **options)
            if failed:
                return failed
            delta = pin.difference(self.robot.model, start, end)
            subdivisions = max(1, math.ceil(float(np.max(np.abs(delta), initial=0.))
                                            / self.collision_joint_step))
            if subdivisions + 1 > self.max_collision_samples:
                return "collision_sample_budget"
            for sample in range(1, subdivisions + 1):
                fraction = sample / subdivisions
                q = pin.integrate(self.robot.model, start, delta * fraction)
                hold_allowances = (None if held_errors is None else
                                   {name: (1-fraction)*error+1e-6 for name, error in held_errors.items()})
                failed = self._state_status(q, obstacles, held_positions, bounds, envelope, hold_allowances, **options)
                if failed:
                    return failed
            return None
        finally:
            self.robot.update(start)

    def joint_limit_status(self, q: Any) -> str | None:
        """Check strict model limits without changing configuration, FK or solver state."""
        return self._joint_limit_status(q)

    def geometry_deviation(self, q1: Any, q2: Any) -> float:
        """Maximum corresponding collider AABB-corner displacement between FK states.

        Include every robot collider, independently of contact exemptions or
        selected task frames. The coordinates share the model's fixed reference
        frame. Restore ``q1`` even if the second state or geometry is invalid.
        """
        return self._geometry_deviation(q1, q2, None, subset=False)

    def _geometry_subset_deviation(self, q1: Any, q2: Any, geometry_names: tuple[str, ...]) -> float:
        """Compare a complete task-owned collider subset without changing collision membership."""
        return self._geometry_deviation(q1, q2, geometry_names, subset=True)

    def _geometry_deviation(
        self, q1: Any, q2: Any, geometry_names: tuple[str, ...] | None, *, subset: bool,
    ) -> float:
        import numpy as np

        start = self.robot.validate_configuration(q1).copy()
        try:
            end = self.robot.validate_configuration(q2)
            bodies = self.robot.geometry.geometryObjects
            indices = tuple(range(len(bodies)))
            if subset:
                if (not isinstance(geometry_names, tuple) or not geometry_names
                        or any(not isinstance(name, str) or not name for name in geometry_names)
                        or len(set(geometry_names)) != len(geometry_names)):
                    raise ValueError("geometry subset requires nonempty unique collider names")
                names = tuple(item.name for item in bodies)
                if (any(not isinstance(name, str) or not name for name in names)
                        or len(set(names)) != len(names)):
                    raise ValueError("robot collision geometry requires unique collider names")
                if set(geometry_names)-set(names):
                    raise ValueError("geometry subset contains an unknown collider")
                selected = frozenset(geometry_names)
                indices = tuple(index for index, name in enumerate(names) if name in selected)
            for index in indices:
                item = bodies[index]
                if index not in self._geometry_corners:
                    shape = item.geometry
                    shape.computeLocalAABB()
                    lo = np.asarray(shape.aabb_local.min_, dtype=float)
                    hi = np.asarray(shape.aabb_local.max_, dtype=float)
                    if (lo.shape != (3,) or hi.shape != (3,) or not np.all(np.isfinite((lo, hi)))
                            or np.any(lo > hi) or np.max(np.abs((lo, hi))) >= 1e100):
                        raise ValueError("robot collision geometry requires finite local bounds")
                    # Robot geometry indices remain stable for this planner;
                    # native shape wrappers need not keep their Python identity.
                    self._geometry_corners[index] = np.asarray(tuple(product(*zip(lo, hi, strict=True))))

            def corners(index: int, item: Any) -> Any:
                pose = self.robot.data.oMi[item.parentJoint] * item.placement
                return self._geometry_corners[index] @ pose.rotation.T + pose.translation

            self.robot.update(start)
            initial = tuple(corners(index, bodies[index]) for index in indices)
            self.robot.update(end)
            return max((float(np.max(np.linalg.norm(corners(index, bodies[index])-previous, axis=1)))
                        for index, previous in zip(indices, initial, strict=True)), default=0.)
        finally:
            self.robot.update(start)

    def plan(
        self,
        start_q: Any,
        frame_targets: tuple[Mapping[str, Any], ...],
        obstacles: tuple[Any, ...],
        held_positions: Mapping[str, float],
        *,
        state_guard: Callable[[Any], str | None] | None = None,
    ) -> FramePlanResult:
        """Roll out ordered simultaneous SE3 goals, restoring the supplied start.

        ``configurations`` contains checked integration endpoints (including
        the start); ``duration_s`` is their integration duration. Additional
        collision samples interpolate each integration segment. Failure paths
        remain diagnostic prefixes and must never be executed as a solution.
        """
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp.model import valid_pose

        self.planning_runs += 1
        if self.execution is None:
            raise ValueError("frame rollout requires an active numerical execution")
        if state_guard is not None and not callable(state_guard):
            raise ValueError("frame planning state_guard must be callable")
        start = self.robot.validate_configuration(start_q).copy()
        if not frame_targets or any(not targets for targets in frame_targets):
            raise ValueError("frame planning requires nonempty target segments")
        goals = tuple({name: pose.copy() for name, pose in targets.items()} for targets in frame_targets)
        for targets in goals:
            if any(not self.robot.model.existFrame(name) or not valid_pose(pose)
                   for name, pose in targets.items()):
                raise ValueError("frame targets require known frames and finite rigid transforms")
        if set(held_positions) - set(self.robot.independent):
            raise ValueError("held positions require independent robot joints")
        if any(not math.isfinite(value) for value in held_positions.values()):
            raise ValueError("held positions must be finite")
        held = dict(held_positions)
        path: list[Any] = []
        steps = completed = samples = 0
        position = rotation = float("inf")
        bounds: dict[int, Any] = {}

        def result(status: str) -> FramePlanResult:
            return FramePlanResult(status == "succeeded", status, tuple(path), steps, position, rotation,
                                   completed, steps * self.config.dt, samples)

        def append(q: Any) -> None:
            value = q.copy()
            value.setflags(write=False)
            path.append(value)

        def validate(q: Any) -> str | None:
            nonlocal samples
            if samples >= self.max_collision_samples:
                return "collision_sample_budget"
            samples += 1
            failed = self._state_status(q, obstacles, held, bounds)
            if failed is not None:
                return failed
            return None if state_guard is None else state_guard(q)

        try:
            self.execution.reset(posture=start)
            failed = validate(start)
            if failed:
                return result(failed)
            append(start)
            q = start
            for targets in goals:
                best_score, last_progress = float("inf"), steps
                while True:
                    self.robot.update(q)
                    residuals = tuple(
                        (float(np.linalg.norm(self.robot.pose(name).translation - target.translation)),
                         float(np.linalg.norm(pin.log3(self.robot.pose(name).rotation.T @ target.rotation))))
                        for name, target in targets.items()
                    )
                    position = max(pair[0] for pair in residuals)
                    rotation = max(pair[1] for pair in residuals)
                    if not math.isfinite(position + rotation):
                        return result("nonfinite_residual")
                    if (position <= self.config.alignment_tolerance_m
                            and rotation <= self.config.alignment_tolerance_rad):
                        completed += 1
                        break
                    if steps >= self.max_steps:
                        return result("step_budget")
                    score = max(position / self.config.alignment_tolerance_m,
                                rotation / self.config.alignment_tolerance_rad)
                    if score < best_score - 1e-3:
                        best_score, last_progress = score, steps
                    elif steps - last_progress >= self.no_progress_steps:
                        return result("no_progress")
                    numeric = self.execution.step(WholeBodyProblem(
                        q=q, frame_targets=targets,
                        obstacles=self.obstacle_window.select(self.robot, obstacles, self.config.activation_distance),
                        held_positions=held,
                    ))
                    if numeric.velocity is None or numeric.status != "solved":
                        return result(f"solver_rejected:{numeric.status}")
                    velocity = np.asarray(numeric.velocity, dtype=float)
                    if velocity.shape != (self.robot.model.nv,) or not np.all(np.isfinite(velocity)):
                        return result("nonfinite_or_invalid_velocity")
                    delta = velocity * self.config.dt
                    following = pin.integrate(self.robot.model, q, delta)
                    # This is constrained integration of a proposed planning
                    # step, never a correction of measured input. Projection
                    # only shortens bounded scalar-joint displacement; continuous
                    # joints retain their manifold coordinates. The modified
                    # segment must pass all ordinary checks below.
                    for name in self.robot.independent:
                        joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                        if joint.nq == 1:
                            following[joint.idx_q] = np.clip(
                                following[joint.idx_q], self.robot.model.lowerPositionLimit[joint.idx_q],
                                self.robot.model.upperPositionLimit[joint.idx_q],
                            )
                    delta = pin.difference(self.robot.model, q, following)
                    subdivisions = max(1, math.ceil(float(np.max(np.abs(delta))) / self.collision_joint_step))
                    if subdivisions > self.max_collision_samples - samples:
                        return result("collision_sample_budget")
                    # Interpolate the projected segment on the joint manifold,
                    # including continuous joints; do not validate the old ray.
                    for sample in range(1, subdivisions + 1):
                        intermediate = pin.integrate(self.robot.model, q, delta * (sample / subdivisions))
                        failed = validate(intermediate)
                        if failed:
                            return result(failed)
                    steps += 1
                    q = following
                    append(q)
            return result("succeeded")
        finally:
            # No planned state or smoothing history may leak into the live
            # measured-state controller, including on exceptions/rejection.
            self.robot.update(start)
            self.execution.reset(posture=start)

    def _state_status(
        self, q: Any, obstacles: tuple[Any, ...], held: Mapping[str, float], bounds: dict[int, Any],
        envelope: Mapping[str, tuple[float, float]] | None = None,
        hold_allowances: Mapping[str, float] | None = None,
        *, _collision_check: Callable[..., str | None] | None = None,
    ) -> str | None:
        failed = self._joint_limit_status(q, envelope)
        if failed:
            return failed
        values = self.robot.positions(q)
        if any(abs(values[name] - value) > (1e-6 if hold_allowances is None else hold_allowances[name])
               for name, value in held.items()):
            return "held_position_mismatch"
        self.robot.update(q)
        return (self._collision_status(obstacles, bounds) if _collision_check is None
                else _collision_check(q, obstacles, bounds))

    def _joint_limit_status(
        self, q: Any, envelope: Mapping[str, tuple[float, float]] | None = None,
    ) -> str | None:
        import numpy as np
        import pinocchio as pin

        q = np.asarray(q, dtype=float)
        if (q.shape != (self.robot.model.nq,) or not np.all(np.isfinite(q))
                or not pin.isNormalized(self.robot.model, q, 1e-6)):
            return "nonfinite_or_invalid_state"
        values = self.robot.positions(q)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq != 1:
                continue
            low, high = ((self.robot.model.lowerPositionLimit[joint.idx_q],
                          self.robot.model.upperPositionLimit[joint.idx_q]) if envelope is None else envelope[name])
            if not low-1e-10 <= values[name] <= high+1e-10:
                return f"joint_limit:{name}:{values[name]:.17g} outside [{low:.17g},{high:.17g}]"
        return None

    def _collision_status(self, obstacles: tuple[Any, ...], bounds: dict[int, Any]) -> str | None:
        import coal
        import numpy as np
        from fastsim_wholebody_qp.model import distance

        threshold = max(0., self.config.safe_distance - self.config.alignment_tolerance_m)
        # All scene geometry is available at every integration sample. The
        # conservative broad phase only elides shapes that cannot touch any
        # complete robot body at this sample; a base radius cannot do that.
        obstacles = self.obstacle_window.select(self.robot, obstacles, threshold)

        def box(shape: Any, pose: Any, key: int | None = None) -> tuple[Any, Any, float] | None:
            if isinstance(shape, (coal.Halfspace, coal.Plane)):
                return None
            key = id(shape) if key is None else key
            if key not in bounds:
                shape.computeLocalAABB()
                lo, hi = np.asarray(shape.aabb_local.min_), np.asarray(shape.aabb_local.max_)
                # Infinite surfaces cannot be excluded by a finite box.
                corners = (np.asarray(tuple(product(*zip(lo, hi, strict=True))))
                           if np.all(np.isfinite(lo)) and np.all(np.isfinite(hi))
                           and np.max(np.abs(np.concatenate((lo, hi)))) < 1e100 else None)
                bounds[key] = (shape, corners)
            _, corners = bounds[key]
            if corners is None:
                return None
            with np.errstate(over="ignore", invalid="ignore"):
                world = corners @ pose.rotation.T + pose.translation
            if not np.all(np.isfinite(world)):
                return None
            lo, hi = world.min(axis=0), world.max(axis=0)
            return lo, hi, max(1., float(np.max(np.abs((lo, hi)))))

        geometry = self.robot.geometry.geometryObjects
        bodies = []
        for index, item in enumerate(geometry):
            pose = self.robot.data.oMi[item.parentJoint] * item.placement
            shape = item.geometry
            # Native wrappers may change on access; negative robot indices are
            # stable and cannot collide with positive scene-shape identities.
            bodies.append((shape, pose, box(shape, pose, -index - 1)))
        scene = tuple((item.shape, item.pose, box(item.shape, item.pose)) for item in obstacles)
        scene_pairs = tuple((index, other) for index in range(len(bodies))
                            for other, obstacle in enumerate(obstacles)
                            if self.frames[index] not in obstacle.allowed_frames)
        scene_skip = _aabb_separated(
            tuple(bodies[index][2] for index, _ in scene_pairs),
            tuple(scene[other][2] for _, other in scene_pairs), threshold,
        )
        self_skip = _aabb_separated(
            tuple(bodies[first][2] for first, _ in self.self_pairs),
            tuple(bodies[second][2] for _, second in self.self_pairs), threshold,
        )
        for (index, other), separated in zip(scene_pairs, scene_skip, strict=True):
            if separated:
                continue
            gap = distance(bodies[index][0], bodies[index][1], scene[other][0], scene[other][1])[0]
            # Invalid distances never establish a collision-free sample.
            if not math.isfinite(gap) or gap < threshold:
                return "scene_collision"
        for (first, second), separated in zip(self.self_pairs, self_skip, strict=True):
            if separated:
                continue
            gap = distance(bodies[first][0], bodies[first][1], bodies[second][0], bodies[second][1])[0]
            if not math.isfinite(gap) or gap < threshold:
                return "self_collision"
        return None


# Function/type authority only, never a collision PASS or planner-owned cache.
_BASIC_NATIVE_OWNER: tuple[Any, ...] | None = None


def _register_basic_native_owner(robot: Any) -> None:
    """Register the already-loaded, ordinary provider before a scoped worker.

    Optional fake planners must not import native providers for this optimization.
    Python wrappers defined elsewhere, including functools.wraps replacements,
    are not authority for the original provider implementation.
    """
    import sys
    from pathlib import Path

    global _BASIC_NATIVE_OWNER
    if _BASIC_NATIVE_OWNER is not None:
        return
    model = sys.modules.get("fastsim_wholebody_qp.model")
    solver = sys.modules.get("fastsim_wholebody_qp.solver")
    pin, coal = sys.modules.get("pinocchio"), sys.modules.get("coal")
    if model is None or solver is None or pin is None or coal is None:
        return
    robot_type, obstacle_type = getattr(model, "RobotModel", None), getattr(solver, "Obstacle", None)
    if type(robot) is not robot_type or obstacle_type is None:
        return
    functions: list[tuple[Any, str, Any]] = [(robot_type, name, getattr(robot_type, name)) for name in
                 ("__init__", "configuration", "positions", "validate_configuration", "update", "pose")]
    functions += [(model, name, getattr(model, name)) for name in ("distance", "transform", "valid_pose")]
    functions += [(obstacle_type, "validate", obstacle_type.validate)]
    for _owner, name, function in functions:
        module = sys.modules.get(function.__module__)
        code = getattr(function, "__code__", None)
        if (module is None or not module.__file__ or code is None or code.co_name != name
                or Path(code.co_filename).resolve() != Path(module.__file__).resolve()
                or module not in (model, solver)):
            return
    critical = [(pin, name, getattr(pin, name)) for name in
                ("difference", "integrate", "neutral", "isNormalized", "computeJointJacobians",
                 "updateFramePlacements", "updateGeometryPlacements", "log3")]
    critical += [(coal, name, getattr(coal, name)) for name in
                 ("distance", "Transform3s", "DistanceRequest", "DistanceResult")]
    if any(getattr(function, "__code__", None) is not None
           or getattr(function, "__name__", None) != name for _, name, function in critical):
        return
    # Also bind module factories and native class descriptors (including inherited
    # shape computeLocalAABB/constructors). No native module is imported here.
    owners: dict[int, Any] = {id(pin): pin, id(coal): coal}
    for module in (pin, coal):
        for value in vars(module).values():
            if isinstance(value, type):
                owners.update((id(base), base) for base in value.__mro__ if base is not object)
    native = [(owner, name, function) for owner in owners.values()
              for name, function in vars(owner).items()
              if callable(function) or hasattr(function, "__func__")]
    shapes = tuple(getattr(coal, name) for name in
                   ("Box", "Sphere", "Cylinder", "Capsule", "Halfspace", "Plane", "BVHModelOBBRSS",
                    "Convex", "ConvexBase") if hasattr(coal, name))
    window = sys.modules.get(__package__+".robot_obstacle_window")
    if window is None:
        return
    window_type = window.RobotObstacleWindow
    windows = tuple((name, getattr(window_type, name)) for name in
                    ("select", "_world_bounds", "_valid_pose", "_halfspace_intersects"))
    _BASIC_NATIVE_OWNER = robot_type, obstacle_type, pin, shapes, tuple(functions+native), window_type, windows


class _BasicSegmentScope:
    """Exact basic PASS receipts for one synchronous, owned C0 call chain.

    Native geometry is owned by WholeBodyCapture, constructed before this worker
    from URDF/hash-checked bytes. The admitted resource reservation excludes a
    concurrent writer; only the original FK/read-only geometry methods may run.
    Shape identity binds that ownership, not mesh-content equivalence via AABB.
    Strict Cartesian/state callbacks never receive a basic collision certificate.
    """

    def __init__(self, planner: Any, state: Any, *, enabled: bool,
                 owner_check: Callable[[], bool] | None = None,
                 owner_context: Callable[[], tuple[Any, ...] | None] | None = None) -> None:
        self.planner, self.state = planner, state
        self.enabled, self.owner_check = enabled, owner_check
        self.owner_context = owner_context
        self.checks = self.reuses = 0
        self.trusted = False
        self._closed = False
        self._context: tuple[Any, ...] | None = None
        self._passes: set[tuple[Any, ...]] = set()

    def close(self) -> None:
        self._passes.clear()
        self._context = None
        self._closed = True

    def _inputs(self) -> tuple[Any, ...] | None:
        import numpy as np

        native = _BASIC_NATIVE_OWNER
        if (not self.enabled or native is None or type(self.planner) is not BoundedFramePlanner
                or (self.owner_check is not None and not self.owner_check())):
            return None
        robot_type, obstacle_type, pin, shapes, functions, window_type, windows = native
        planner, robot = self.planner, self.planner.robot
        from ..unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

        if (type(planner.config) is not WholeBodyQPConfig or _aabb_separated is not _BASIC_AABB_FUNCTION
                or type(robot) is not robot_type or type(robot.model) is not pin.Model
                or type(robot.geometry) is not pin.GeometryModel):
            return None
        if any(vars(owner).get(name) is not original for owner, name, original in functions):
            return None
        for owner, name, original in functions:
            if owner is robot_type and getattr(getattr(robot, name), "__func__", None) is not original:
                return None
        if any(getattr(getattr(planner, name), "__func__", None) is not original
               for name, original in _BASIC_PLANNER_FUNCTIONS):
            return None
        if (type(planner.obstacle_window) is not window_type
                or any(getattr(window_type, name) is not original
                       or getattr(getattr(planner.obstacle_window, name), "__func__",
                                  getattr(planner.obstacle_window, name)) is not original
                       for name, original in windows)):
            return None

        def array(value: Any) -> Any:
            values = np.asarray(value)
            return values.shape, values.dtype.str, values.tobytes()

        geometries = tuple(robot.geometry.geometryObjects)
        if any(type(item.geometry) not in shapes for item in geometries):
            return None
        owned = None if self.owner_context is None else self.owner_context()
        if self.owner_context is not None and owned is None:
            return None
        return (
            owned,
            id(self.state), self.state.timestamp, array(self.state.world_from_model.homogeneous),
            id(robot), id(robot.model), id(robot.geometry), tuple(robot.independent),
            array(robot.model.lowerPositionLimit), array(robot.model.upperPositionLimit),
            tuple(array(pose.homogeneous) for pose in robot.model.jointPlacements),
            tuple(planner.frames), tuple(planner.self_pairs), planner.collision_joint_step,
            planner.max_collision_samples, id(planner.config), planner.config.safe_distance,
            planner.config.alignment_tolerance_m, planner.config.alignment_tolerance_rad,
            tuple((item.name, item.geometry, item.parentJoint, item.parentFrame,
                   array(item.placement.homogeneous)) for item in geometries),
            obstacle_type, pin, shapes,
        )

    def check(self, start: Any, end: Any, obstacles: Any, held: Mapping[str, float], *,
              measured_start: bool = False) -> str | None:
        restore = None
        try:
            if _BASIC_NATIVE_OWNER is not None and type(self.planner.robot) is _BASIC_NATIVE_OWNER[0]:
                restore = self.planner.robot.validate_configuration(start).copy()
            return self._check(start, end, obstacles, held, measured_start=measured_start)
        except BaseException:
            self._passes.clear()
            self._context = None
            self.trusted = False
            if restore is not None:
                self.planner.robot.update(restore)
            raise

    def _check(self, start: Any, end: Any, obstacles: Any, held: Mapping[str, float], *,
               measured_start: bool) -> str | None:
        import numpy as np

        if self._closed:
            raise RuntimeError("basic segment scope is closed")
        context = self._inputs()
        self.trusted = False
        key = None
        if context is not None and type(obstacles) is tuple and type(measured_start) is bool:
            assert _BASIC_NATIVE_OWNER is not None
            _, obstacle_type, pin, shapes, *_ = _BASIC_NATIVE_OWNER
            obstacle_validate = next(function for owner, name, function in _BASIC_NATIVE_OWNER[4]
                                     if owner is obstacle_type and name == "validate")
            if all(type(item) is obstacle_type and type(item.pose) is pin.SE3 and type(item.shape) in shapes
                   and getattr(item.validate, "__func__", None) is obstacle_validate for item in obstacles):
                def array(value: Any) -> Any:
                    values = np.asarray(value)
                    return values.shape, values.dtype.str, values.tobytes()
                scene = tuple((item.name, item.shape, array(item.pose.homogeneous),
                               array(item.linear_velocity), array(item.angular_velocity),
                               frozenset(item.allowed_frames)) for item in obstacles)
                context = (*context, scene)
                self.trusted = True
                key = array(start), array(end), tuple(sorted(held.items())), measured_start
        if context is None or key is None:
            self._passes.clear()
            self._context = None
        elif context != self._context:
            self._passes.clear()
            self._context = context
        if key is not None and key in self._passes:
            for item in obstacles:
                item.validate()
            self.planner.robot.update(start)
            self.reuses += 1
            return None
        self.checks += 1
        try:
            result: str | None = self.planner.validate_segment(
                start, end, obstacles, held, measured_start=measured_start)
            if result is not None:
                self._passes.clear()
                self._context = None
                return result
            after = self._inputs()
            if result is None and key is not None and after is not None:
                scene_after = tuple((item.name, item.shape, array(item.pose.homogeneous),
                                     array(item.linear_velocity), array(item.angular_velocity),
                                     frozenset(item.allowed_frames)) for item in obstacles)
                if (*after, scene_after) == context:
                    if len(self._passes) >= 32:
                        self._passes.clear()
                    self._passes.add(key)
            return result
        except BaseException:
            self._passes.clear()
            self._context = None
            raise


class _BasicCollisionPointScope(_BasicSegmentScope):
    """Collision-only PASS at exact points in one fresh owned C1 worker.

    Segment limit/envelope/held checks and FK always execute. This scope never
    publishes a segment or Cartesian/state-guard certificate.
    """

    def __init__(self, planner: Any, state: Any, *, enabled: bool,
                 owner_context: Callable[[tuple[Any, ...]], tuple[Any, ...] | None] | None = None) -> None:
        super().__init__(planner, state, enabled=enabled)
        self._point_owner_context = self._point_owner_original = owner_context
        self._native_context_in_progress: tuple[Any, ...] | None = None
        self.authority_wall_s = 0.0
        self.collision_wall_s = 0.0

    def close(self) -> None:
        super().close()
        self._point_owner_context = self._point_owner_original = None
        self._native_context_in_progress = None

    def _point_context(self, obstacles: Any) -> tuple[Any, ...] | None:
        started = time.perf_counter()
        try:
            import numpy as np

            if (self._closed or type(self) is not _BasicCollisionPointScope
                    or self.owner_context is not None or self.owner_check is not None
                    or self._point_owner_context is not self._point_owner_original
                    or any(inspect.getattr_static(_BasicCollisionPointScope, name) is not original
                           for name, original in _BASIC_COLLISION_POINT_FUNCTIONS)
                    or any(getattr(getattr(self, name), "__func__", None) is not original
                           or getattr(getattr(self, name), "__self__", None) is not self
                           for name, original in _BASIC_COLLISION_POINT_FUNCTIONS
                           if name in {"_inputs", "_point_context", "_collision_check", "check", "close"})):
                return None
            context = self._inputs()
            if context is None or type(obstacles) is not tuple:
                return None
            if self._point_owner_context is not None:
                self._native_context_in_progress = context
                try:
                    owned = self._point_owner_context(context)
                finally:
                    self._native_context_in_progress = None
                if owned is None:
                    return None
                context = (*context, owned)
            assert _BASIC_NATIVE_OWNER is not None
            _, obstacle_type, pin, shapes, *_ = _BASIC_NATIVE_OWNER
            validate = next(original for owner, name, original in _BASIC_NATIVE_OWNER[4]
                            if owner is obstacle_type and name == "validate")
            if not all(type(item) is obstacle_type and type(item.pose) is pin.SE3 and type(item.shape) in shapes
                       and getattr(item.validate, "__func__", None) is validate for item in obstacles):
                return None

            def array(value: Any) -> Any:
                values = np.asarray(value)
                return values.shape, values.dtype.str, values.tobytes()

            return (*context, tuple((item.name, item.shape, array(item.pose.homogeneous),
                                     array(item.linear_velocity), array(item.angular_velocity),
                                     frozenset(item.allowed_frames)) for item in obstacles))
        finally:
            self.authority_wall_s += time.perf_counter() - started

    def check(self, start: Any, end: Any, obstacles: Any, held: Mapping[str, float], *,
              measured_start: bool = False) -> str | None:
        restore = None
        try:
            self.trusted = False
            if self._closed:
                raise RuntimeError("collision point scope is closed")
            if _BASIC_NATIVE_OWNER is not None and type(self.planner.robot) is _BASIC_NATIVE_OWNER[0]:
                restore = self.planner.robot.validate_configuration(start).copy()
            known = all(getattr(getattr(self, name), "__func__", None) is original
                        and getattr(getattr(self, name), "__self__", None) is self
                        for name, original in _BASIC_COLLISION_POINT_FUNCTIONS
                        if name in {"_inputs", "_point_context", "_collision_check", "check", "close"})
            known = (known and type(self) is _BasicCollisionPointScope
                     and type(self.planner) is BoundedFramePlanner
                     and all(inspect.getattr_static(_BasicCollisionPointScope, name) is original
                             for name, original in _BASIC_COLLISION_POINT_FUNCTIONS)
                     and all(getattr(getattr(self.planner, name), "__func__", None) is original
                             and getattr(getattr(self.planner, name), "__self__", None) is self.planner
                             for name, original in _BASIC_PLANNER_FUNCTIONS))
            if not known:
                self._passes.clear()
                self._context = None
                failure: str | None = self.planner.validate_segment(
                    start, end, obstacles, held, measured_start=measured_start,
                )
                return failure
            result: str | None = self.planner._validate_segment(
                start, end, obstacles, held, measured_start=measured_start, _collision_check=self._collision_check,
            )
            if result is not None:
                self._passes.clear()
                self._context = None
            return result
        except BaseException:
            self._passes.clear()
            self._context = None
            self.trusted = False
            if restore is not None:
                self.planner.robot.update(restore)
            raise

    def _collision_check(self, q: Any, obstacles: Any, bounds: dict[int, Any]) -> str | None:
        import numpy as np

        try:
            if self._closed:
                raise RuntimeError("collision point scope is closed")
            known = all(getattr(getattr(self, name), "__func__", None) is original
                        and getattr(getattr(self, name), "__self__", None) is self
                        for name, original in _BASIC_COLLISION_POINT_FUNCTIONS
                        if name in {"_inputs", "_point_context", "_collision_check", "check", "close"})
            context = self._point_context(obstacles) if known else None
            key = None
            self.trusted = context is not None
            if context is None or type(q) is not np.ndarray:
                self._passes.clear()
                self._context = None
            else:
                key = q.shape, q.dtype.str, q.tobytes()
                if self._context != context:
                    self._passes.clear()
                    self._context = context
                if key in self._passes:
                    for item in obstacles:
                        item.validate()
                    if self._point_context(obstacles) == context:
                        self.reuses += 1
                        return None
                    self._passes.clear()
                    self._context = None
            self.checks += 1
            started = time.perf_counter()
            try:
                result: str | None = self.planner._collision_status(obstacles, bounds)
            finally:
                self.collision_wall_s += time.perf_counter() - started
            if result is not None:
                self._passes.clear()
                self._context = None
            elif key is not None and context is not None:
                if self._point_context(obstacles) == context:
                    if len(self._passes) >= 32:
                        self._passes.clear()
                    self._passes.add(key)
                else:
                    self._passes.clear()
                    self._context = None
                    self.trusted = False
            return result
        except BaseException:
            self._passes.clear()
            self._context = None
            self.trusted = False
            raise


_BASIC_COLLISION_POINT_FUNCTIONS = tuple((name, inspect.getattr_static(_BasicCollisionPointScope, name)) for name in
                                       ("__init__", "__new__", "__getattribute__", "__setattr__", "_inputs", "close",
                                        "check", "_point_context", "_collision_check"))

_BASIC_PLANNER_FUNCTIONS = tuple((name, getattr(BoundedFramePlanner, name)) for name in
                                 ("validate_segment", "_validate_segment", "joint_limit_status", "_joint_limit_status",
                                  "_state_status", "_collision_status", "geometry_deviation",
                                  "_geometry_subset_deviation", "_geometry_deviation"))

_BASIC_AABB_FUNCTION = _aabb_separated
