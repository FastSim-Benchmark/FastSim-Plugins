"""Sampled whole-robot tail checks with vectorized conservative broad phase.

Identical native narrow-phase distances, permissions and clearance threshold to
BoundedFramePlanner; only the repeated Cartesian-product construction is removed.
"""

import math

import numpy as np


def separated(first_low, first_high, second_low, second_high, threshold):
    with np.errstate(invalid="ignore", over="ignore"):
        gap = np.maximum(0.0, np.maximum(first_low - second_high, second_low - first_high))
        lower = np.linalg.norm(gap, axis=-1)
        scale = np.maximum(1.0, np.maximum(np.max(np.abs(first_low), axis=-1), np.max(np.abs(first_high), axis=-1)))
        scale = np.maximum(scale, np.maximum(np.max(np.abs(second_low), axis=-1), np.max(np.abs(second_high), axis=-1)))
    return (
        np.isfinite(lower)
        & np.isfinite(scale)
        & (lower > threshold + 64 * np.finfo(float).eps * np.maximum(scale, threshold))
    )


def validate_samples(planner, samples, obstacles, held):
    import coal
    import pinocchio as pin
    from fastsim_wholebody_qp.model import distance

    robot = planner.robot
    geometry = robot.geometry.geometryObjects
    planner._continuation_collision_detail = None
    threshold = max(0.0, planner.config.safe_distance - planner.config.alignment_tolerance_m)
    # These native shapes are owned immutable capture resources. Keys retain
    # their object, and world-box hits require the exact current pose bytes.
    if not hasattr(planner, "_continuation_local_boxes"):
        planner._continuation_local_boxes = {}
        planner._continuation_world_boxes = {}
    corners = planner._continuation_local_boxes
    world_boxes = planner._continuation_world_boxes

    def local(shape):
        key = id(shape)
        if key not in corners:
            value = None
            if not isinstance(shape, (coal.Halfspace, coal.Plane)):
                shape.computeLocalAABB()
                lo = np.asarray(shape.aabb_local.min_)
                hi = np.asarray(shape.aabb_local.max_)
                if np.isfinite(lo).all() and np.isfinite(hi).all() and np.max(np.abs((lo, hi))) < 1e100:
                    value = (0.5 * (lo + hi), 0.5 * (hi - lo))
            corners[key] = (shape, value)
        return corners[key][1]

    def box(shape, c, pose):
        if c is None:
            return np.full(3, -np.inf), np.full(3, np.inf)
        key = (id(shape), pose.homogeneous.tobytes())
        if key not in world_boxes:
            center = pose.rotation @ c[0] + pose.translation
            extent = np.abs(pose.rotation) @ c[1]
            world_boxes[key] = (center - extent, center + extent)
        return world_boxes[key]

    bodies = [g.geometry for g in geometry]
    bc = [local(s) for s in bodies]
    batches = []
    for q, elapsed in samples:
        failure = planner.joint_limit_status(q)
        if failure:
            return failure, 0
        positions = robot.positions(q)
        if any(abs(positions[n] - v) > 1e-6 for n, v in held.items()):
            return "held_position_mismatch", 0
        robot.update(q)
        poses = [robot.data.oMi[g.parentJoint] * g.placement for g in geometry]
        boxes = np.asarray([box(shape, c, p) for shape, c, p in zip(bodies, bc, poses)])
        batches.append((elapsed, poses, boxes))
    full_boxes = np.asarray([b[2] for b in batches])
    swept_low = full_boxes[:, :, 0, :].min(axis=(0, 1))
    swept_high = full_boxes[:, :, 1, :].max(axis=(0, 1))
    sc = [local(o.shape) for o in obstacles]
    stationary = np.array([not np.any(o.linear_velocity) and not np.any(o.angular_velocity) for o in obstacles])
    initial_boxes = np.asarray([box(o.shape, c, o.pose) for o, c in zip(obstacles, sc)])
    if len(obstacles):
        keep = ~(stationary & separated(swept_low, swept_high, initial_boxes[:, 0], initial_boxes[:, 1], threshold))
        obstacles = tuple(o for o, k in zip(obstacles, keep) if k)
        sc = [c for c, k in zip(sc, keep) if k]
        initial_boxes = initial_boxes[keep]
        stationary = stationary[keep]
    allowed = np.array([[frame in o.allowed_frames for o in obstacles] for frame in planner.frames], dtype=bool)
    pairs = np.asarray(planner.self_pairs, dtype=int).reshape(-1, 2)
    cache = {}
    checks = 0
    for elapsed, poses, boxes in batches:
        scene_poses = [
            o.pose
            if fixed
            else pin.SE3(
                pin.exp3(o.angular_velocity * elapsed) @ o.pose.rotation,
                o.pose.translation + o.linear_velocity * elapsed,
            )
            for o, fixed in zip(obstacles, stationary)
        ]
        sb = np.asarray(
            [
                b if fixed else box(o.shape, c, p)
                for b, fixed, o, c, p in zip(initial_boxes, stationary, obstacles, sc, scene_poses)
            ]
        )
        if len(obstacles):
            skip = (
                separated(boxes[:, None, 0, :], boxes[:, None, 1, :], sb[None, :, 0, :], sb[None, :, 1, :], threshold)
                | allowed
            )
            for i, j in zip(*np.nonzero(~skip)):
                key = (i, "scene", j, poses[i].homogeneous.tobytes(), scene_poses[j].homogeneous.tobytes())
                if key not in cache:
                    cache[key] = distance(bodies[i], poses[i], obstacles[j].shape, scene_poses[j])[0]
                    checks += 1
                if not math.isfinite(cache[key]) or cache[key] < threshold:
                    planner._continuation_collision_detail = {
                        "robot": geometry[int(i)].name,
                        "obstacle": obstacles[j].name,
                        "elapsed_s": elapsed,
                        "distance_m": cache[key],
                        "threshold_m": threshold,
                    }
                    return "scene_collision", checks
        if len(pairs):
            skip = separated(
                boxes[pairs[:, 0], 0], boxes[pairs[:, 0], 1], boxes[pairs[:, 1], 0], boxes[pairs[:, 1], 1], threshold
            )
            for i, j in pairs[~skip]:
                key = (i, "self", j, poses[i].homogeneous.tobytes(), poses[j].homogeneous.tobytes())
                if key not in cache:
                    cache[key] = distance(bodies[i], poses[i], bodies[j], poses[j])[0]
                    checks += 1
                if not math.isfinite(cache[key]) or cache[key] < threshold:
                    return "self_collision", checks
    live = {id(s) for s in bodies} | {id(o.shape) for o in obstacles}
    if len(corners) > 20000:
        planner._continuation_local_boxes = {k: v for k, v in corners.items() if k in live}
        world_boxes.clear()  # Dropped native objects must not leave reusable-id hits.
    if len(world_boxes) > 32768:
        world_boxes.clear()
    return None, checks


def path_samples(robot, knots, velocities, period, delay, max_joint_step):
    """Keep path corners; sample straight runs at the planner's existing joint resolution.

    Variable speed along a straight run changes its time law, so each spatial
    sample is mapped back to its actual piecewise-linear playback time.
    """
    import pinocchio as pin

    breaks = [0]

    def same_direction(a, b):
        aa = float(a @ a)
        bb = float(b @ b)
        if aa < 1e-24 or bb < 1e-24:
            return aa < 1e-24 and bb < 1e-24
        factor = float(a @ b) / aa
        return factor > 0 and np.max(np.abs(b - factor * a)) < 1e-12

    for i in range(1, len(velocities)):
        if not same_direction(velocities[i - 1], velocities[i]):
            breaks.append(i)
    breaks.append(len(velocities))
    samples = [(knots[0], delay)]
    for a, b in zip(breaks, breaks[1:]):
        delta = pin.difference(robot.model, knots[a], knots[b])
        n = max(1, math.ceil(float(np.max(np.abs(delta))) / max_joint_step))
        lengths = np.array([np.linalg.norm(v) * period for v in velocities[a:b]])
        cumulative = np.r_[0.0, np.cumsum(lengths)]
        for k in range(1, n + 1):
            fraction = k / n
            distance = fraction * cumulative[-1]
            if distance < 1e-20:
                relative = b * period
            else:
                j = min(len(lengths) - 1, int(np.searchsorted(cumulative, distance, side="left") - 1))
                j = max(0, j)
                relative = (a + j + (distance - cumulative[j]) / lengths[j]) * period
            samples.append((pin.integrate(robot.model, knots[a], delta * fraction), delay + relative))
    return samples
