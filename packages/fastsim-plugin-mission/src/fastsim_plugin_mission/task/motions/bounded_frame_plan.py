"""Bounded, simulator-free multi-frame rollout with sampled collision validation.

This is a local feasibility check, not a complete path planner or a continuous
collision certificate. Every returned configuration is checked against the full
scene and the numerical solver's explicit self-collision policy.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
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
        execution: WholeBodyExecution,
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
            failed = self._state_status(start, obstacles, held_positions, bounds, envelope, hold_allowances)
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
                failed = self._state_status(q, obstacles, held_positions, bounds, envelope, hold_allowances)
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
        import numpy as np

        start = self.robot.validate_configuration(q1).copy()
        try:
            end = self.robot.validate_configuration(q2)
            bodies = self.robot.geometry.geometryObjects
            for index, item in enumerate(bodies):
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
            initial = tuple(corners(index, item) for index, item in enumerate(bodies))
            self.robot.update(end)
            return max((float(np.max(np.linalg.norm(corners(index, item) - previous, axis=1)))
                        for index, (item, previous) in enumerate(zip(bodies, initial, strict=True))), default=0.)
        finally:
            self.robot.update(start)

    def plan(
        self,
        start_q: Any,
        frame_targets: tuple[Mapping[str, Any], ...],
        obstacles: tuple[Any, ...],
        held_positions: Mapping[str, float],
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
            return self._state_status(q, obstacles, held, bounds)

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
    ) -> str | None:
        failed = self._joint_limit_status(q, envelope)
        if failed:
            return failed
        values = self.robot.positions(q)
        if any(abs(values[name] - value) > (1e-6 if hold_allowances is None else hold_allowances[name])
               for name, value in held.items()):
            return "held_position_mismatch"
        self.robot.update(q)
        return self._collision_status(obstacles, bounds)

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
