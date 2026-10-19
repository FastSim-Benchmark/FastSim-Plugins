"""Checked composition of public Cartesian IK paths, without solver mutation.

These untimed model paths use one measured warm branch and the caller's explicit
holds. Sampled admission never establishes native tracking or continuous collision.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from itertools import pairwise
from typing import Any

from .bounded_frame_plan import FramePlanResult, _aabb_separated


def _frames(planner: Any, targets: Mapping[str, Any], strict: Sequence[str]) -> None:
    from fastsim_wholebody_qp.model import valid_pose

    if any(not planner.robot.model.existFrame(name) or not valid_pose(pose) for name, pose in targets.items()):
        raise ValueError("Cartesian targets require known frames and finite rigid transforms")
    if set(strict)-set(planner.frames):
        raise ValueError("strict tool frames require modeled collision geometry")


def _world_aabb(
    shape: Any, pose: Any, bounds: dict[int, Any], key: int, *,
    pose_validator: Callable[[Any], bool] | None = None,
) -> Any:
    """Transform frozen local bounds; never reuse a sampled world placement."""
    import coal
    import numpy as np
    from fastsim_wholebody_qp.model import valid_pose

    if not (valid_pose if pose_validator is None else pose_validator)(pose):
        raise ValueError("Cartesian broad phase requires finite rigid geometry poses")
    if isinstance(shape, (coal.Halfspace, coal.Plane)):
        return None  # Unbounded occupied geometry always keeps its exact check.
    if key not in bounds:
        shape.computeLocalAABB()
        lower = np.asarray(shape.aabb_local.min_, dtype=float).copy()
        upper = np.asarray(shape.aabb_local.max_, dtype=float).copy()
        if (lower.shape != (3,) or upper.shape != (3,) or not np.all(np.isfinite((lower, upper)))
                or np.any(lower > upper)):
            raise ValueError("Cartesian broad phase requires finite ordered local shape bounds")
        # Some native shapes represent an unbounded extent with finite sentinels.
        local = None if np.max(np.abs((lower, upper))) >= 1e100 else (lower, upper)
        bounds[key] = (shape, local)
    _, local = bounds[key]
    if local is None:
        return None
    lower, upper = local
    with np.errstate(over="ignore", invalid="ignore"):
        center = pose.act(lower*.5+upper*.5)
        extent = np.abs(pose.rotation)@(upper*.5-lower*.5)
        low, high = center-extent, center+extent
    if not np.all(np.isfinite((low, high))):
        raise ValueError("Cartesian broad phase requires finite transformed shape bounds")
    return low, high, max(1., float(np.max(np.abs((low, high)))))


def _checked_path(
    planner: Any, configurations: Sequence[Any], obstacles: Any, held_positions: Mapping[str, float],
    steady_targets: Mapping[str, Any], strict_tool_frames: Sequence[str],
    state_guard: Callable[[Any], str | None] | None,
    *, _segment_check: Any = None,
) -> tuple[str | None, int]:
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp.model import distance

    if len(configurations) == 0:
        raise ValueError("Cartesian validation requires a nonempty path")
    robot = planner.robot
    start = robot.validate_configuration(configurations[0]).copy()
    samples = 0
    # Shape data is frozen for this one check. Stable negative robot indices
    # handle native wrappers; positive scene keys retain their shape references.
    local_bounds: dict[int, Any] = {}
    try:
        _frames(planner, steady_targets, strict_tool_frames)
        if (set(held_positions)-set(robot.independent)
                or any(not math.isfinite(value) for value in held_positions.values())):
            raise ValueError("Cartesian holds require finite independent coordinates")
        strict = set(strict_tool_frames)
        strict_indices = tuple(index for index, frame in enumerate(planner.frames) if frame in strict)
        strict_self_pairs = tuple((a, b) for a, b in planner.self_pairs
                                  if planner.frames[a] in strict or planner.frames[b] in strict)
        if len(configurations) > planner.max_collision_samples:
            return "collision_sample_budget", 0
        path = tuple(robot.validate_configuration(q).copy() for q in configurations)
        spans = tuple(pin.difference(robot.model, a, b) for a, b in pairwise(path))
        subdivisions = tuple(max(1, math.ceil(float(np.max(np.abs(delta), initial=0.))
                                               /planner.collision_joint_step)) for delta in spans)
        if 1+sum(subdivisions) > planner.max_collision_samples:
            return "collision_sample_budget", 0

        def guard(q: Any) -> str | None:
            nonlocal samples
            samples += 1
            robot.update(q)
            for name, target in steady_targets.items():
                actual = robot.pose(name)
                if (np.linalg.norm(actual.translation-target.translation) > planner.config.alignment_tolerance_m
                        or np.linalg.norm(pin.log3(target.rotation.T@actual.rotation))
                        > planner.config.alignment_tolerance_rad):
                    return f"steady_frame_pose:{name}"
            geometries = robot.geometry.geometryObjects
            poses = tuple(robot.data.oMi[item.parentJoint]*item.placement for item in geometries)
            strict_obstacles = (planner.obstacle_window.select(robot, obstacles, planner.config.safe_distance)
                                if strict else ())
            body_bounds = (tuple(_world_aabb(item.geometry, pose, local_bounds, -index-1,
                                           pose_validator=planner.obstacle_window._valid_pose)
                                 for index, (item, pose) in enumerate(zip(geometries, poses, strict=True)))
                           if strict else ())
            scene_bounds = tuple(_world_aabb(item.shape, item.pose, local_bounds, id(item.shape),
                                            pose_validator=planner.obstacle_window._valid_pose)
                                 for item in strict_obstacles)
            scene_pairs = tuple((index, other) for index in strict_indices
                                for other, obstacle in enumerate(strict_obstacles)
                                if planner.frames[index] not in obstacle.allowed_frames)
            scene_skip = np.zeros((len(geometries), len(strict_obstacles)), dtype=bool)
            if scene_pairs:
                scene_skip[tuple(zip(*scene_pairs, strict=True))] = _aabb_separated(
                    tuple(body_bounds[index] for index, _ in scene_pairs),
                    tuple(scene_bounds[other] for _, other in scene_pairs), planner.config.safe_distance)
            self_skip = np.broadcast_to(_aabb_separated(
                tuple(body_bounds[a] for a, _ in strict_self_pairs),
                tuple(body_bounds[b] for _, b in strict_self_pairs), planner.config.safe_distance),
                (len(strict_self_pairs),))
            for index, item in enumerate(geometries):
                frame = planner.frames[index]
                if frame not in strict:
                    continue
                for other, obstacle in enumerate(strict_obstacles):
                    if frame in obstacle.allowed_frames:
                        continue
                    if scene_skip[index, other]:
                        continue
                    gap = float(distance(item.geometry, poses[index], obstacle.shape, obstacle.pose)[0])
                    if not math.isfinite(gap) or gap < planner.config.safe_distance:
                        return f"strict_tool_scene_clearance:{frame}:{obstacle.name}"
            for (a, b), separated in zip(strict_self_pairs, self_skip, strict=True):
                if separated:
                    continue
                gap = float(distance(geometries[a].geometry, poses[a], geometries[b].geometry, poses[b])[0])
                if not math.isfinite(gap) or gap < planner.config.safe_distance:
                    return f"strict_tool_self_clearance:{planner.frames[a]}:{planner.frames[b]}"
            if state_guard is not None:
                reason = state_guard(q.copy())
                if reason is not None and (not isinstance(reason, str) or not reason):
                    raise ValueError("Cartesian state guard must return None or a nonempty reason")
                return reason
            return None

        if len(path) == 1:
            failed = (planner.validate_segment if _segment_check is None else _segment_check)(
                start, start, tuple(obstacles), held_positions, measured_start=True)
            return (failed or guard(start)), samples
        for index, (a, b, delta, count) in enumerate(zip(path[:-1], path[1:], spans, subdivisions, strict=True)):
            failed = (planner.validate_segment if _segment_check is None else _segment_check)(
                a, b, tuple(obstacles), held_positions, measured_start=index == 0)
            if failed:
                return failed, samples
            if index == 0:
                failed = guard(a)
                if failed:
                    return failed, samples
            for step in range(1, count+1):
                failed = guard(pin.integrate(robot.model, a, delta*(step/count)))
                if failed:
                    return failed, samples
        return None, samples
    finally:
        robot.update(start)


def validate_cartesian_path(
    planner: Any, configurations: Sequence[Any], obstacles: Any, held_positions: Mapping[str, float], *,
    steady_targets: Mapping[str, Any], strict_tool_frames: Sequence[str],
    state_guard: Callable[[Any], str | None] | None = None,
) -> str | None:
    """Recheck a complete model or timed path; never touch numerical history.

    Use the existing raw first-segment recovery contract and the same bounded
    joint-manifold sampling grid. Tool scene/self gaps additionally require the
    full safe distance. Explicit contact and self-pair exclusions remain active.
    Restore the first configuration's FK even on rejection or exceptions.
    """
    return _checked_path(planner, configurations, tuple(obstacles), held_positions,
                         steady_targets, strict_tool_frames, state_guard)[0]


def _validate_cartesian_path(
    planner: Any, configurations: Sequence[Any], obstacles: Any, held_positions: Mapping[str, float], *,
    steady_targets: Mapping[str, Any], strict_tool_frames: Sequence[str],
    state_guard: Callable[[Any], str | None] | None = None, _segment_check: Any = None,
) -> str | None:
    if (validate_cartesian_path, _checked_path) != _BASIC_CARTESIAN_FUNCTIONS:
        return validate_cartesian_path(planner, configurations, obstacles, held_positions,
                                       steady_targets=steady_targets, strict_tool_frames=strict_tool_frames,
                                       state_guard=state_guard)
    return _checked_path(planner, configurations, tuple(obstacles), held_positions,
                         steady_targets, strict_tool_frames, state_guard, _segment_check=_segment_check)[0]


def _simplify_path(
    planner: Any, configurations: Sequence[Any], mandatory: Sequence[int], obstacles: Any,
    held_positions: Mapping[str, float], steady_targets: Mapping[str, Any],
    strict_tool_frames: Sequence[str], state_guard: Callable[[Any], str | None] | None,
) -> tuple[list[Any], int, int]:
    """Select checked chords between authored endpoints, with finite extra work.

    The original complete path must already have passed admission. Failed chords
    split at an original knot; exhausted searches retain the original subpath.
    The returned counters are private diagnostics, not a timing/IK certificate.
    """
    import numpy as np
    import pinocchio as pin

    robot = planner.robot
    original = tuple(configurations)
    anchors = tuple(sorted(set(mandatory)))
    if (not original or not anchors or anchors[0] != 0 or anchors[-1] != len(original)-1
            or any(type(index) is not int or not 0 <= index < len(original) for index in anchors)):
        raise ValueError("Cartesian simplification requires original endpoints and valid authored anchors")
    spans = tuple(pin.difference(robot.model, a, b) for a, b in pairwise(original))
    continuous = tuple(joint.idx_v for joint in robot.model.joints
                       if joint.nq == 2 and joint.nv == 1 and joint.shortname().startswith("JointModelR"))
    kept = [0]
    pending = list(reversed(tuple(pairwise(anchors))))
    attempts = charged = 0
    epsilon = 64*np.finfo(float).eps
    try:
        while pending:
            first, last = pending.pop()
            if last-first <= 1:
                kept.append(last)
                continue
            if attempts >= 16:
                kept.extend(range(first+1, last+1))
                continue
            attempts += 1
            delta = pin.difference(robot.model, original[first], original[last])
            segment_spans = spans[first:last]
            cumulative = np.asarray([math.fsum(float(span[axis]) for span in segment_spans)
                                     for axis in range(robot.model.nv)])
            scale = np.asarray([max(1., math.fsum(abs(float(span[axis])) for span in segment_spans),
                                    abs(float(delta[axis]))) for axis in range(robot.model.nv)])
            # Only arithmetic roundoff is allowed here. An equivalent endpoint
            # cannot replace the original continuous-joint winding or pi branch.
            same_branch = np.all(np.abs(cumulative-delta) <= epsilon*scale)
            ambiguous = any(abs(abs(float(value[axis]))-math.pi) <= epsilon*math.pi
                            for axis in continuous for value in (*segment_spans, delta))
            subdivisions = max(1, math.ceil(float(np.max(np.abs(delta), initial=0.))
                                            /planner.collision_joint_step))
            extra_midpoint = subdivisions % 2
            estimate = 1+subdivisions+extra_midpoint
            if same_branch and not ambiguous:
                if estimate > planner.max_collision_samples-charged:
                    kept.extend(range(first+1, last+1))
                    continue
                charged += estimate  # Includes samples an early rejection might not visit.
                failure, _ = _checked_path(
                    planner, (original[first], original[last]), obstacles, held_positions,
                    steady_targets, strict_tool_frames, state_guard,
                )
                if failure is None and extra_midpoint:
                    # An odd grid omits the center of a nonlinear FK chord.
                    # Check it completely before discarding any original knot.
                    midpoint = pin.integrate(robot.model, original[first], delta*.5)
                    failure, _ = _checked_path(
                        planner, (midpoint,), obstacles, held_positions,
                        steady_targets, strict_tool_frames, state_guard,
                    )
                if failure is None:
                    kept.append(last)
                    continue
            middle = (first+last)//2
            pending.extend(((middle, last), (first, middle)))
        return [original[index] for index in kept], attempts, charged
    finally:
        robot.update(original[0])


def checked_cartesian_plan(
    planner: Any, start_q: Any, frame_targets: Sequence[Mapping[str, Any]], obstacles: Any,
    held_positions: Mapping[str, float], *, steady_targets: Mapping[str, Any],
    strict_tool_frames: Sequence[str], state_guard: Callable[[Any], str | None] | None = None,
) -> FramePlanResult:
    """Compose one public warm-start branch under a shared waypoint budget.

    Only independent coordinates absent from the supplied holds are active.
    Failed results contain no executable prefix. Duration counts joint path
    segments at config.dt; the transfer factory owns physical time mapping.
    """
    import numpy as np
    import pinocchio as pin
    from fastsim_kinematics import CapturedKinematics

    planner.planning_runs += 1
    robot = planner.robot
    start = robot.validate_configuration(start_q).copy()
    path = [start]
    mandatory = [0]
    completed = samples = 0
    position = rotation = float("inf")

    def result(status: str) -> FramePlanResult:
        values = []
        if status == "succeeded":
            for q in path:
                value = q.copy()
                value.setflags(write=False)
                values.append(value)
        steps = len(path)-1
        return FramePlanResult(status == "succeeded", status, tuple(values), steps, position, rotation,
                               completed, steps*planner.config.dt, samples)

    try:
        if not frame_targets or any(not targets for targets in frame_targets):
            raise ValueError("Cartesian planning requires nonempty target segments")
        goals = tuple({name: pose.copy() for name, pose in targets.items()} for targets in frame_targets)
        _frames(planner, steady_targets, strict_tool_frames)
        for targets in goals:
            _frames(planner, targets, strict_tool_frames)
            for name in set(targets) & set(steady_targets):
                a, b = targets[name], steady_targets[name]
                if (np.linalg.norm(a.translation-b.translation) > planner.config.alignment_tolerance_m
                        or np.linalg.norm(pin.log3(a.rotation.T@b.rotation)) > planner.config.alignment_tolerance_rad):
                    raise ValueError("Cartesian target conflicts with a steady frame")
        if (set(held_positions)-set(robot.independent)
                or any(not math.isfinite(value) for value in held_positions.values())):
            raise ValueError("Cartesian holds require finite independent coordinates")
        held = dict(held_positions)
        active = tuple(name for name in robot.independent if name not in held)
        model = None if not active else CapturedKinematics(robot.urdf, active, held, fixed_coordinates=True)
        if model is not None:
            model.set_default_cspace_seeds([])
        obstacles = tuple(obstacles)

        def endpoint_error(q: Any, targets: Mapping[str, Any]) -> tuple[float, float]:
            robot.update(q)
            residuals = tuple((float(np.linalg.norm(robot.pose(name).translation-pose.translation)),
                               float(np.linalg.norm(pin.log3(pose.rotation.T@robot.pose(name).rotation))))
                              for name, pose in targets.items())
            return max(pair[0] for pair in residuals), max(pair[1] for pair in residuals)

        def kinematic_pose(pose: Any) -> tuple[Any, Any]:
            quaternion = np.array(pin.Quaternion(pose.rotation).coeffs())[[3, 0, 1, 2]]
            return pose.translation.copy(), quaternion

        for targets in goals:
            targets = {**targets, **steady_targets}
            position, rotation = endpoint_error(path[-1], targets)
            if (position <= planner.config.alignment_tolerance_m
                    and rotation <= planner.config.alignment_tolerance_rad):
                completed += 1
                mandatory.append(len(path)-1)
                continue
            if model is None:
                return result("no_free_joints")
            available = planner.max_steps-len(path)+1
            if available < 2:
                return result("step_budget")
            positions = robot.positions(path[-1])
            poses = {name: robot.pose(name).copy() for name in targets}
            if any(not model.effective_bounds[name][0] <= positions[name] <= model.effective_bounds[name][1]
                   for name in active):
                return result("cartesian_start_limits")
            required = 1+max(2, *(max(math.ceil(float(np.linalg.norm(poses[name].translation-target.translation))/.005),
                                      math.ceil(float(np.linalg.norm(pin.log3(poses[name].rotation.T@target.rotation)))/.025))
                                  for name, target in targets.items()))
            if required > available:
                return result("step_budget")
            proposed = model.multi_frame_cartesian_path(
                start=np.array([positions[name] for name in active]),
                start_poses={name: kinematic_pose(pose) for name, pose in poses.items()},
                goal_poses={name: kinematic_pose(pose) for name, pose in targets.items()}, max_waypoints=available,
            )
            if proposed is None:
                return result("cartesian_ik_rejected")
            proposed = np.asarray(proposed, dtype=float)
            if (proposed.ndim != 2 or proposed.shape[1] != len(active) or len(proposed) < 2
                    or not np.isfinite(proposed).all()
                    or not np.array_equal(proposed[0], [positions[name] for name in active])):
                return result("invalid_cartesian_path")
            if len(path)+len(proposed)-1 > planner.max_steps:
                return result("step_budget")
            path.extend(robot.configuration({**held, **dict(zip(active, row, strict=True))}) for row in proposed[1:])
            position, rotation = endpoint_error(path[-1], targets)
            if (position > planner.config.alignment_tolerance_m or rotation > planner.config.alignment_tolerance_rad):
                return result("cartesian_endpoint_residual")
            completed += 1
            mandatory.append(len(path)-1)
        failed, samples = _checked_path(planner, path, obstacles, held, steady_targets,
                                        strict_tool_frames, state_guard)
        if failed is None:
            simplified, _, _ = _simplify_path(planner, path, mandatory, obstacles, held, steady_targets,
                                            strict_tool_frames, state_guard)
            if len(simplified) < len(path):
                path = simplified
                failed, samples = _checked_path(planner, path, obstacles, held, steady_targets,
                                                strict_tool_frames, state_guard)
        return result(failed or "succeeded")
    finally:
        robot.update(start)


_BASIC_CARTESIAN_FUNCTIONS = (validate_cartesian_path, _checked_path)

_BASIC_CARTESIAN_HELPERS = tuple((name, globals()[name]) for name in
                                 ("_validate_cartesian_path", "_frames", "_world_aabb", "_aabb_separated"))
