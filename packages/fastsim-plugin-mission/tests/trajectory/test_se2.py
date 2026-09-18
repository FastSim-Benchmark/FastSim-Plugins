from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from fastsim_plugin_mission.trajectory import (
    JointLimits,
    SE2Segment,
    SE2TrajectoryRequest,
    TrajectoryError,
    TrajectoryRequest,
    parameterize_polyline,
    parameterize_se2,
)


def arc_request(segments, **kwargs):
    points = [segments[0].start]
    for segment in segments:
        points.extend(segment.position(i / segment.sample_count) for i in range(1, segment.sample_count + 1))
    return SE2TrajectoryRequest(
        waypoints=tuple(points),
        limits=(
            JointLimits("x", "m", 0.5, 0.8, 2),
            JointLimits("y", "m", 0.5, 0.8, 2),
            JointLimits("yaw", "rad", 0.8, 1.2, 3),
        ),
        sample_period_s=0.01,
        max_duration_s=100,
        segments=tuple(segments),
        **kwargs,
    )


@pytest.mark.parametrize("rotation", [False, True])
def test_dense_search_samples_do_not_throttle_straight_or_rotation_speed(rotation):
    duration = []
    for count in (60, 1200):
        segment = SE2Segment((0., 0., 0.), 0. if rotation else 30., 0., 12. if rotation else 0., count)
        request = replace(
            arc_request([segment]), sample_period_s=1/60,
            limits=(JointLimits("x", "m", 5., 2., 8.), JointLimits("y", "m", 5., 2., 8.),
                    JointLimits("yaw", "rad", 3., 2., 8.)),
        )
        trajectory = parameterize_se2(request)
        axis = 2 if rotation else 0
        peak = max(abs(v[axis]) for v in trajectory.velocities)
        bound = 3. if rotation else 5.
        assert .995 * bound <= peak <= bound * (1 + 1.e-9)
        duration.append(trajectory.duration_s)
    assert duration[0] == pytest.approx(duration[1])


@pytest.mark.parametrize(
    "length,curvature,rotation",
    [
        (math.pi / 2, 1, 0),
        (-math.pi / 2, 1, 0),
        (math.pi, -2, 0),
        (2, 0, 0),
        (0, 0, 3 * math.pi),
    ],
)
def test_analytic_curve_derivatives_and_sampling_envelope(length, curvature, rotation):
    segment = SE2Segment((0.0, 0.0, 3.0), length, curvature, rotation, 100)
    request = arc_request([segment])
    trajectory = parameterize_se2(request)
    q, v, a = map(np.asarray, (trajectory.positions, trajectory.velocities, trajectory.accelerations))
    assert len(trajectory.stop_indices) == 2
    assert q[0] == pytest.approx(segment.start)
    assert q[-1] == pytest.approx(segment.position(1))
    assert v[[0, -1]] == pytest.approx(0)
    assert a[[0, -1]] == pytest.approx(0)
    if segment.angle:
        progress = (q[:, 2] - segment.start[2]) / segment.angle
    else:
        direction = np.array([math.cos(segment.start[2]), math.sin(segment.start[2])])
        progress = (q[:, :2] - np.array(segment.start[:2])) @ direction / segment.length
    assert np.min(np.diff(progress)) >= -1e-12
    assert np.max(np.diff(progress)) <= 1 / segment.sample_count + 1e-12
    assert np.min(np.linalg.norm(v[1:-1], axis=1)) > 0
    assert q == pytest.approx(np.asarray([segment.position(float(s)) for s in progress]))
    padded = np.concatenate([np.repeat(q[:1], 3, axis=0), q, np.repeat(q[-1:], 3, axis=0)])
    for order, name in [(1, "max_velocity"), (2, "max_acceleration"), (3, "max_jerk")]:
        bound = np.array([getattr(limit, name) for limit in request.limits])
        assert np.all(np.abs(np.diff(padded, n=order, axis=0) / request.sample_period_s**order) <= bound + 1e-6)
    assert np.all(abs(v) <= np.array([j.max_velocity for j in request.limits]) + 1e-10)
    assert np.all(abs(a) <= np.array([j.max_acceleration for j in request.limits]) + 1e-10)
    assert np.all(
        abs(np.diff(a, axis=0) / request.sample_period_s) <= np.array([j.max_jerk for j in request.limits]) + 1e-8
    )


def test_one_arc_no_longer_stops_at_every_sample():
    request = arc_request([SE2Segment((0.0, 0.0, 0.0), math.pi / 2, 1, 0, 60)])
    curve = parameterize_se2(request)
    polyline = parameterize_polyline(
        TrajectoryRequest(
            request.waypoints,
            request.limits,
            request.sample_period_s,
            100,
            max_samples=65536,
        )
    )
    assert len(curve.stop_indices) == 2
    assert len(polyline.stop_indices) == 61
    assert curve.duration_s < polyline.duration_s * 0.5
    slow = parameterize_se2(replace(request, minimum_duration_s=curve.duration_s * 2))
    assert slow.duration_s >= curve.duration_s * 2


@pytest.mark.parametrize(
    "curvature,length,rotation,expected_stops", [(1, 0.5, 0, 2), (0, 0.5, 0, 3), (1, -0.5, 0, 3), (0, 0, 0.5, 3)]
)
def test_merge_equal_curvature_but_stop_for_curvature_change_reverse_or_rotation(
    curvature, length, rotation, expected_stops
):
    first = SE2Segment((0.0, 0.0, 0.0), 0.5, 1, 0, 20)
    second = SE2Segment(first.position(1), length, curvature, rotation, 20)
    trajectory = parameterize_se2(arc_request([first, second]))
    assert len(trajectory.stop_indices) == expected_stops


def test_arc_extrema_obey_position_limits_between_original_samples():
    request = arc_request([SE2Segment((0.0, 0.0, 0.0), 2 * math.pi, 1, 0, 2)])
    assert max(abs(point[0]) for point in request.waypoints) < 1e-12
    with pytest.raises(TrajectoryError, match="POSITION_LIMIT"):
        replace(request, limits=(replace(request.limits[0], min_position=-0.5, max_position=0.5), *request.limits[1:]))


def test_stationary_axes_do_not_limit_straight_travel():
    request = arc_request([SE2Segment((0.0, 0.0, 0.0), 1.0, 0.0, 0.0, 20)])
    original = parameterize_se2(request)
    limits = (request.limits[0], replace(request.limits[1], max_velocity=1e-9), request.limits[2])
    assert parameterize_se2(replace(request, limits=limits)).duration_s == original.duration_s


def test_invalid_curve_evidence_and_budget_are_rejected():
    request = arc_request([SE2Segment((0.0, 0.0, 0.0), 1, 1, 0, 20)])
    for changes in [
        {"segments": ()},
        {"waypoints": (*request.waypoints[:-1], (9.0, 9.0, 9.0))},
        {"segments": (replace(request.segments[0], sample_count=19),)},
    ]:
        with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
            replace(request, **changes)
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        parameterize_se2(replace(request, max_samples=20))
    with pytest.raises(TrajectoryError, match=r"exclusively|cannot also"):
        SE2Segment((0.0, 0.0, 0.0), 1, 1, 1, 2)


@pytest.mark.parametrize("count", [1, 2])
def test_stationary_se2_request_needs_no_curve_primitive(count):
    template = arc_request([SE2Segment((0.0, 0.0, 0.0), 1.0, 0.0, 0.0, 2)])
    request = replace(template, waypoints=((0.0, 0.0, 0.0),) * count, segments=(), minimum_duration_s=0.1)
    result = parameterize_se2(request)
    assert result.duration_s == pytest.approx(0.1)
    assert result.positions == ((0.0, 0.0, 0.0),) * 11
    assert result.backend == "ruckig-scalar-se2/2"


def polynomial_run(reverse=False):
    """Known curve x=t, y=.02*t^4, degree-elevated to seven and subdivided."""
    from fastsim_plugin_mission.trajectory import bezier

    controls = tuple((i / 7, .02 * (math.comb(i, 4) if i >= 4 else 0) / math.comb(7, 4)) for i in range(8))
    yaw = math.pi if reverse else 0.
    sign = -1 if reverse else 1
    left, right = bezier.split(controls)
    first = SE2Segment((-1., 0., yaw), sign * 1., 0., 0., 100)
    second = SE2Segment((0., 0., yaw), sign * .5, 0., 0., 100, left)
    third = SE2Segment(second.position(1), sign * .5, 0., 0., 100, right)
    return first, second, third


@pytest.mark.parametrize("reverse", [False, True])
def test_c2_junctions_share_nonzero_speed_and_preserve_geometry(reverse):
    segments = polynomial_run(reverse)
    request = arc_request(segments)
    trajectory = parameterize_se2(request)
    assert trajectory.stop_indices == (0, len(trajectory.positions) - 1)
    q, v, a = map(np.asarray, (trajectory.positions, trajectory.velocities, trajectory.accelerations))
    assert np.all(np.linalg.norm(v[1:-1], axis=1) > 0)
    moving = q[:, 0] >= 0
    assert q[moving, 1] == pytest.approx(.02 * q[moving, 0]**4, abs=1e-10)
    yaw = np.arctan(.08 * q[moving, 0]**3) + (math.pi if reverse else 0)
    assert q[moving, 2] == pytest.approx(yaw, abs=1e-10)
    assert np.all(abs(v) <= np.array([limit.max_velocity for limit in request.limits]) + 1e-8)
    assert np.all(abs(a) <= np.array([limit.max_acceleration for limit in request.limits]) + 1e-8)
    assert np.all(abs(np.diff(a, axis=0) / request.sample_period_s)
                  <= np.array([limit.max_jerk for limit in request.limits]) + 1e-7)
    # The long straight retains its own speed limit, despite slower curve caps.
    assert max(np.linalg.norm(v[q[:, 0] < -.2, :2], axis=1)) > .45
    slow = parameterize_se2(replace(request, minimum_duration_s=trajectory.duration_s * 2))
    assert slow.duration_s >= trajectory.duration_s * 2
    assert len(slow.stop_indices) == 2


def test_bezier_rejects_malformed_geometry_and_changed_collision_evidence():
    first, second, third = polynomial_run()
    for controls in (second.control_points[:7], ((math.nan, 0.),) * 8, ((0., 0.),) * 8):
        with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
            replace(second, control_points=controls)
    with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
        replace(second, rotation=.5)
    request = arc_request((first, second, third))
    points = list(request.waypoints)
    points[150] = (points[150][0], points[150][1] + .001, points[150][2])
    with pytest.raises(TrajectoryError, match="disagree"):
        replace(request, waypoints=tuple(points))
    with pytest.raises(TrajectoryError, match="POSITION_LIMIT"):
        replace(request, limits=(request.limits[0], replace(request.limits[1], max_position=.01), request.limits[2]))
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        parameterize_se2(replace(request, max_duration_s=.01))
