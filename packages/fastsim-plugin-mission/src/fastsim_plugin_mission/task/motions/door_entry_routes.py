"""Bounded geometric entry candidates; callers must validate full robot paths."""

from __future__ import annotations

from itertools import product
from typing import Any


def entry_routes(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    panel: Any,
    region: Any,
    normal: Any,
    hinge: Any,
    axis: Any,
    direction: float,
    clearance: float,
    *,
    contact_geometry: Any = None,
) -> tuple[tuple[Any, ...], ...]:
    """Return at most twenty fixed-orientation routes, excluding the current pose.

    Five surface queries cover the nearest patch and a distributed panel grid.
    Each depth offers direct routes followed by routes around the free edge.
    Support bounds include
    the complete panel and every supplied hand collider, relative to the actual
    hand frame origin. When supplied, contact_geometry is a nonempty subset of
    those colliders that must enter the inside half-space. It defines only the
    shallow destination's normal offset; the wrist need not enter that half-space
    before a finger can push. The original whole-tool entry depth follows as a
    second candidate, since the shallower path can be obstructed. Equal depths
    are deduplicated. Full-tool support still defines the outer/free-edge path.
    Candidates grant no collision or reachability exemption:
    the caller must check the complete scene and articulated robot trajectory.
    The measured robot configuration and frame placements are never changed.
    """
    import coal
    import numpy as np
    import pinocchio as pin

    if not np.isfinite(clearance) or clearance <= 0:
        raise ValueError("entry clearance must be finite and positive")
    if direction not in (-1., 1.):
        raise ValueError("entry direction must be -1 or 1")
    hand_geometry = tuple(hand_geometry)
    if contact_geometry is None:
        contact_geometry = hand_geometry
    else:
        contact_geometry = tuple(contact_geometry)
        if not contact_geometry or any(not any(item is hand for hand in hand_geometry) for item in contact_geometry):
            raise ValueError("entry contact geometry must be a nonempty subset of hand geometry")
    contact_ids = {id(item) for item in contact_geometry}
    normal, axis = np.array(normal, dtype=float), np.array(axis, dtype=float)
    for vector, name in ((normal, "normal"), (axis, "axis")):
        if vector.shape != (3,) or not np.all(np.isfinite(vector)) or np.linalg.norm(vector) <= 1e-12:
            raise ValueError(f"entry {name} must be a finite nonzero three-vector")
        vector /= np.linalg.norm(vector)
    radial = direction * np.cross(axis, normal)
    if np.linalg.norm(radial) <= 1e-12:
        raise ValueError("entry surface normal must not be parallel to the hinge axis")
    radial /= np.linalg.norm(radial)
    along = np.cross(normal, radial)
    basis = np.column_stack((radial, along, normal))
    origin = hinge.translation
    measured = robot.pose(hand_frame)
    center = measured.translation.copy()
    rotation = measured.rotation.copy()

    if isinstance(panel.shape, coal.Box):
        vertices = np.array(list(product(*zip(-panel.shape.halfSide, panel.shape.halfSide, strict=True))))
    elif isinstance(panel.shape, coal.BVHModelOBBRSS):
        vertices = np.asarray(panel.shape.vertices())
    else:
        raise ValueError("door entry routes require triangle-mesh or box panel geometry")
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices) or not np.all(np.isfinite(vertices)):
        raise ValueError("door entry panel requires finite vertices")
    panel_points = (vertices @ panel.pose.rotation.T + panel.pose.translation - origin) @ basis
    lower, upper = panel_points.min(axis=0), panel_points.max(axis=0)

    hand_points = []
    contact_points = []
    for geometry in hand_geometry:
        geometry.geometry.computeLocalAABB()
        box = geometry.geometry.aabb_local
        pose = robot.data.oMi[geometry.parentJoint] * geometry.placement
        corners = np.array(list(product(*zip(box.min_, box.max_, strict=True))))
        projected = (corners @ pose.rotation.T + pose.translation - center) @ basis
        hand_points.extend(projected)
        if id(geometry) in contact_ids:
            contact_points.extend(projected)
    if not hand_points or not np.all(np.isfinite(hand_points)):
        raise ValueError("door entry requires hand collision geometry with finite bounds")
    hand_lower, hand_upper = np.min(hand_points, axis=0), np.max(hand_points, axis=0)
    contact_lower = np.min(contact_points, axis=0)
    free_edge = upper[0] - hand_lower[0] + clearance
    outside = lower[2] - hand_upper[2] - clearance
    start = (center - origin) @ basis
    precision = max(1e-9, clearance * 1e-6)

    # Surface queries resolve gaps, non-pushable faces and occluded mesh skins.
    # Sampling door-relative fractions avoids world axes and asset coordinates.
    seeds = [center]
    for radial_fraction, height_fraction in product((.25, .75), repeat=2):
        point = lower + (upper - lower) * np.array([radial_fraction, height_fraction, 1.])
        seeds.append(origin + basis @ point)
    surfaces: list[Any] = []
    for seed in seeds:
        point = np.asarray(region.closest(panel, normal, seed, hinge, axis, direction)).copy()
        if not any(np.linalg.norm(point - previous) <= precision for previous in surfaces):
            surfaces.append(point)

    depths = [clearance - contact_lower[2]]
    full_depth = clearance - hand_lower[2]
    if abs(full_depth - depths[0]) > precision:
        depths.append(full_depth)
    candidates: list[tuple[Any, ...]] = []
    for depth in depths:
        direct, around = [], []
        for surface in surfaces:
            endpoint = (surface - origin) @ basis
            endpoint[2] += depth
            target = pin.SE3(rotation, origin + basis @ endpoint)
            direct.append((target,))
            outside_start = np.array([start[0], start[1], outside])
            outside_edge = np.array([free_edge, endpoint[1], outside])
            inside_edge = np.array([free_edge, endpoint[1], endpoint[2]])
            waypoints = []
            previous = center
            for point in (outside_start, outside_edge, inside_edge, endpoint):
                position = origin + basis @ point
                if np.linalg.norm(position - previous) > precision:
                    waypoints.append(pin.SE3(rotation, position))
                    previous = position
            around.append(tuple(waypoints) if waypoints else (target,))
        candidates.extend((*direct, *around))
    routes: list[tuple[Any, ...]] = []
    for route in candidates:
        if not any(len(route) == len(previous) and all(
            np.linalg.norm(a.translation - b.translation) <= precision
            for a, b in zip(route, previous, strict=True)
        ) for previous in routes):
            routes.append(route)
    return tuple(routes)


def route_clear(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    route: Any,
    obstacles: Any,
    clearance: float,
) -> bool:
    """Certify fixed-orientation tool translations against all scene obstacles.

    Individual frame/obstacle exemptions are respected. Each segment and pair
    uses a bounded 1-Lipschitz distance certificate, including its start. Missing
    certification is False, even when sparse samples could appear safe. This
    checks the terminal tool only; it does not certify articulated reachability,
    robot self-collision, or future motion of the scene. No spatial center filter
    is used, so a distant obstacle origin cannot hide a nearby part of its mesh.
    """
    return _route_clear_failure(robot, hand_frame, hand_geometry, route, obstacles, clearance) is None


def _route_clear_failure(
    robot: Any,
    hand_frame: str,
    hand_geometry: Any,
    route: Any,
    obstacles: Any,
    clearance: float,
) -> dict[str, Any] | None:
    """Return the first rejection from the same certificate, without rechecking.

    Indices are zero-based. The reported gap is distance minus clearance, and
    the sample pose belongs to the collider rather than the hand frame. Values
    are detached JSON primitives; a nonfinite numeric value is represented by
    None. A missing rejection has exactly the meaning of route_clear's True.
    """
    import numpy as np

    if not np.isfinite(clearance) or clearance <= 0:
        raise ValueError("entry clearance must be finite and positive")
    measured = robot.pose(hand_frame)
    route, obstacles, hand_geometry = tuple(route), tuple(obstacles), tuple(hand_geometry)
    if not hand_geometry:
        raise ValueError("door entry requires hand collision geometry")
    for target in route:
        if not np.all(np.isfinite(target.translation)) or not np.all(np.isfinite(target.rotation)):
            raise ValueError("entry route poses must be finite")
        if not np.allclose(target.rotation, measured.rotation, rtol=0., atol=1e-10):
            raise ValueError("entry route clearance supports fixed-orientation translations only")
    pairs: list[tuple[Any, Any, Any, Any, Any]] = []
    for geometry in hand_geometry:
        frame = robot.model.frames[geometry.parentFrame].name
        pose = robot.data.oMi[geometry.parentJoint] * geometry.placement
        pairs.extend((geometry.geometry, pose, obstacle, frame, geometry) for obstacle in obstacles
                     if frame not in obstacle.allowed_frames)
    previous = measured.translation
    for segment_index, target in enumerate(route or (measured,)):
        displacement = target.translation - previous
        for shape, pose, obstacle, frame, geometry in pairs:
            start = pose.copy()
            start.translation += previous - measured.translation
            failure = _translation_failure(shape, start, obstacle, displacement, clearance)
            if failure is not None:
                failure.update(
                    hand_frame=hand_frame,
                    geometry_frame=frame if isinstance(frame, str) else None,
                    geometry_name=_available_name(geometry),
                    obstacle_name=_available_name(obstacle),
                    segment_index=segment_index,
                    segment_endpoint=_pose_primitives(target),
                )
                return failure
        previous = target.translation
    return None


def _translation_clear(shape: Any, pose: Any, obstacle: Any, displacement: Any, clearance: float) -> bool:
    return _translation_failure(shape, pose, obstacle, displacement, clearance) is None


def _translation_failure(
    shape: Any, pose: Any, obstacle: Any, displacement: Any, clearance: float,
) -> dict[str, Any] | None:
    import numpy as np
    from fastsim_wholebody_qp.model import distance

    length = float(np.linalg.norm(displacement))
    direction = displacement / length if length > 1e-12 else np.zeros(3)
    travelled = 0.
    for sample_index in range(256):
        candidate = pose.copy()
        candidate.translation += direction * travelled
        measured_distance = distance(shape, candidate, obstacle.shape, obstacle.pose)[0]
        gap = measured_distance - clearance
        finite = np.isfinite(gap)
        if not finite or gap < 0:
            return _translation_rejection(
                "collision" if finite else "nonfinite", candidate, sample_index,
                travelled, length, measured_distance, gap, clearance,
            )
        remaining = length - travelled
        if remaining <= gap:
            return None
        if gap <= 1e-9:
            return _translation_rejection(
                "no_progress", candidate, sample_index, travelled, length, measured_distance, gap, clearance,
            )
        sampled_travelled = travelled
        travelled += .9 * gap
    return _translation_rejection(
        "budget", candidate, sample_index, sampled_travelled, length, measured_distance, gap, clearance,
    )


def _translation_rejection(
    reason: str, candidate: Any, sample_index: int, travelled: float, length: float,
    measured_distance: float, gap: float, clearance: float,
) -> dict[str, Any]:
    return {
        "reason": reason,
        "sample_index": sample_index,
        "sample_count": sample_index + 1,
        "travelled_m": _finite_number(travelled),
        "length_m": _finite_number(length),
        "distance_m": _finite_number(measured_distance),
        "gap_m": _finite_number(gap),
        "clearance_m": _finite_number(clearance),
        "sample_pose": _pose_primitives(candidate),
    }


def _finite_number(value: Any) -> float | None:
    import math

    number = float(value)
    return number if math.isfinite(number) else None


def _pose_primitives(pose: Any) -> dict[str, Any]:
    return {
        "rotation": [[_finite_number(value) for value in row] for row in pose.rotation],
        "translation": [_finite_number(value) for value in pose.translation],
    }


def _available_name(value: Any) -> str | None:
    name = getattr(value, "name", None)
    return name if isinstance(name, str) else None
