"""Measured tool exit proposals and bounded future-door parking certificates."""

from __future__ import annotations

import math
from itertools import product
from typing import Any


def _corners(shape: Any, pose: Any) -> Any:
    import numpy as np

    shape.computeLocalAABB()
    low, high = np.asarray(shape.aabb_local.min_), np.asarray(shape.aabb_local.max_)
    if (low.shape != (3,) or high.shape != (3,) or not np.all(np.isfinite((low, high)))
            or np.any(low > high) or np.max(np.abs((low, high))) >= 1e100):
        raise ValueError("door exit geometry requires finite local bounds")
    return np.asarray(tuple(product(*zip(low, high, strict=True)))) @ pose.rotation.T + pose.translation


def _axis(axis: Any) -> Any:
    import numpy as np

    result = np.array(axis, dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)) or np.linalg.norm(result) <= 1e-12:
        raise ValueError("door exit hinge axis must be a finite nonzero three-vector")
    return result / np.linalg.norm(result)


def _future_support(points: Any, hinge: Any, axis: Any, angle: float, direction: Any) -> float:
    """Exact support maximum of rotating bounding corners over a hinge arc."""
    import numpy as np

    relative = points - hinge.translation
    parallel = np.outer(relative @ axis, axis)
    radial = relative - parallel
    a, b = radial @ direction, np.cross(axis, radial) @ direction
    c = (parallel + hinge.translation) @ direction
    maximum = np.maximum(a + c, a * math.cos(angle) + b * math.sin(angle) + c)
    if abs(angle) >= 2 * math.pi:
        maximum = np.hypot(a, b) + c
    else:
        low, high = sorted((0., angle))
        critical = np.arctan2(b, a)
        turns = np.ceil((low - critical) / (2 * math.pi))
        in_arc = critical + turns * (2 * math.pi) <= high
        maximum = np.where(in_arc, np.hypot(a, b) + c, maximum)
    return float(np.max(maximum))


def parked_tool_clear(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    endpoint: Any,
    moving_geometry: Any,
    hinge: Any,
    axis: Any,
    angle: float,
    clearance: float,
    *,
    support_direction: Any = None,
) -> bool:
    """Certify every current hand collider against the complete future hinge arc.

    The measured aperture and wrist orientation remain fixed. A support bound
    can certify an entire arc; otherwise adaptive signed-distance samples use
    the analytic radius * angle Lipschitz motion bound, at most 256 per pair.
    Contact exemptions never apply to a parked hand. This covers the supplied
    rigid door descendants, not unknown articulation or physical prediction.
    """
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp.model import distance

    if not math.isfinite(angle) or not math.isfinite(clearance) or clearance <= 0:
        raise ValueError("door exit arc and positive clearance must be finite")
    axis = _axis(axis)
    hand_geometry, moving_geometry = tuple(hand_geometry), tuple(moving_geometry)
    if not hand_geometry or not moving_geometry:
        raise ValueError("door exit requires hand and moving door collision geometry")
    measured = robot.pose(hand_frame)
    if (not np.all(np.isfinite(endpoint.translation)) or not np.all(np.isfinite(endpoint.rotation))
            or not np.allclose(endpoint.rotation, measured.rotation, rtol=0., atol=1e-10)):
        raise ValueError("door exit supports finite fixed-orientation endpoints only")
    displacement = endpoint.translation - measured.translation
    length = float(np.linalg.norm(displacement))
    direction = displacement / length if length > 1e-12 else None
    if direction is None and support_direction is not None:
        # A remembered exit direction accelerates the same support proof at
        # the measured parking pose. It never displaces measured geometry.
        direction = _axis(support_direction)
    for geometry in hand_geometry:
        pose = robot.data.oMi[geometry.parentJoint] * geometry.placement
        pose = pose.copy()
        pose.translation += displacement
        hand_points = _corners(geometry.geometry, pose)
        for obstacle in moving_geometry:
            points = _corners(obstacle.shape, obstacle.pose)
            if direction is not None:
                support = _future_support(points, hinge, axis, angle, direction)
                if float(np.min(hand_points @ direction)) - support >= clearance:
                    continue
            radius = float(np.max(np.linalg.norm(np.cross(axis, points - hinge.translation), axis=1)))
            travelled = 0.
            for _ in range(256):
                rotation = pin.exp3(axis * math.copysign(travelled, angle))
                movement = pin.SE3(rotation, hinge.translation - rotation @ hinge.translation)
                gap = distance(geometry.geometry, pose, obstacle.shape, movement * obstacle.pose)[0] - clearance
                if not math.isfinite(gap) or gap < 0:
                    return False
                remaining = abs(angle) - travelled
                if radius * remaining <= gap:
                    break
                if gap <= 1e-9:
                    return False
                travelled += .9 * gap / radius
            else:
                return False
    return True


def _shorter_parked_exit(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    endpoint: Any,
    moving_geometry: Any,
    hinge: Any,
    axis: Any,
    angle: float,
    clearance: float,
) -> tuple[tuple[Any, ...], int] | None:
    """Try one shorter endpoint on a previously certified positive exit ray.

    Eight parking checks include the original endpoint and at most seven fixed
    fractions toward it. Return the first certified shorter pose, not a minimum
    or a reachability certificate. Current-scene and full robot paths remain the
    caller's responsibility. Never change FK or the original endpoint.
    """
    import numpy as np

    hand_geometry, moving_geometry = tuple(hand_geometry), tuple(moving_geometry)
    measured = robot.pose(hand_frame)
    with np.errstate(over="ignore", invalid="ignore"):
        displacement = endpoint.translation-measured.translation
        length = float(np.linalg.norm(displacement))
    if not math.isfinite(length) or length <= 1e-12:
        raise ValueError("shorter door exit requires a positive finite withdrawal ray")
    if not parked_tool_clear(robot, hand_frame, hand_geometry, endpoint, moving_geometry,
                             hinge, axis, angle, clearance):
        return None
    checks = 1
    precision = max(1e-9, clearance*1e-6)
    minimum = clearance+precision
    for index in range(1, 8):
        candidate = endpoint.copy()
        candidate.translation = measured.translation+displacement*(1.-2.**-index)
        candidate_length = float(np.linalg.norm(candidate.translation-measured.translation))
        if not minimum <= candidate_length < length:
            continue
        checks += 1
        if parked_tool_clear(robot, hand_frame, hand_geometry, candidate, moving_geometry,
                             hinge, axis, angle, clearance):
            return (candidate,), checks
    return None


def exit_routes(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    handle: Any,
    panel: Any,
    hinge: Any,
    axis: Any,
    angle: float,
    clearance: float,
    *,
    moving_geometry: Any = None,
) -> tuple[tuple[Any, ...], ...]:
    """Return at most twelve distinct direct exits, shortest first, from geometry.

    Directions are away from the handle's geometric center and both signs of
    the measured tool, handle and panel axes. The first length separates the
    complete hand and handle support bounds. A second length, when needed,
    separates the hand from the entire future door support along that ray.
    Every returned endpoint passes the complete supplied moving-door sweep.
    Callers must still check the current-scene tool route and full robot path.
    The push contact normal has no role in withdrawal.
    """
    import numpy as np
    import pinocchio as pin

    if not math.isfinite(angle) or not math.isfinite(clearance) or clearance <= 0:
        raise ValueError("door exit arc and positive clearance must be finite")
    axis = _axis(axis)
    hand_geometry = tuple(hand_geometry)
    moving_geometry = (panel, handle) if moving_geometry is None else tuple(moving_geometry)
    if not hand_geometry or not moving_geometry:
        raise ValueError("door exit requires hand and moving door collision geometry")
    measured = robot.pose(hand_frame)
    hand_points = np.concatenate(tuple(
        _corners(item.geometry, robot.data.oMi[item.parentJoint] * item.placement) for item in hand_geometry
    ))
    handle_points = _corners(handle.shape, handle.pose)
    door_points = tuple(_corners(item.shape, item.pose) for item in moving_geometry)
    away = measured.translation - np.mean(handle_points, axis=0)
    directions: list[Any] = []
    for vector in (away, *(sign * pose.rotation[:, index]
                          for pose in (measured, handle.pose, panel.pose)
                          for index in range(3) for sign in (1., -1.))):
        norm = float(np.linalg.norm(vector))
        if norm > 1e-12:
            unit = vector / norm
            if not any(float(unit @ previous) >= .985 for previous in directions):
                directions.append(unit)
    candidates: list[tuple[float, Any]] = []
    for vector in directions:
        hand_lower = float(np.min(hand_points @ vector))
        precision = max(1e-9, clearance * 1e-6)
        initial = max(clearance, float(np.max(handle_points @ vector)) - hand_lower + clearance) + precision
        extended = max(initial, max(_future_support(points, hinge, axis, angle, vector)
                                    for points in door_points) - hand_lower + clearance + precision)
        lengths = (initial,) if extended - initial <= 1e-9 else (initial, extended)
        for length in lengths:
            endpoint = pin.SE3(measured.rotation, measured.translation + vector * length)
            if parked_tool_clear(robot, hand_frame, hand_geometry, endpoint, moving_geometry,
                                 hinge, axis, angle, clearance):
                candidates.append((length, endpoint))
                break
    candidates.sort(key=lambda item: item[0])
    return tuple((pose,) for _, pose in candidates[:12])
