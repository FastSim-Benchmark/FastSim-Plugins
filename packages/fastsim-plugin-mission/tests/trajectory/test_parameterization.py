from __future__ import annotations

import math
from dataclasses import replace
from itertools import pairwise

import numpy as np
import pytest

from fastsim_plugin_mission.trajectory import JointLimits, TrajectoryError, TrajectoryRequest, parameterize_polyline
from fastsim_plugin_mission.trajectory.config import decode_trajectory_profiles
from fastsim_plugin_mission.trajectory.ruckig import _vertices


def request(points=((0.0, 0.0), (1.0, 2.0)), **kwargs):
    return TrajectoryRequest(
        waypoints=points,
        limits=(JointLimits("x", "m", 0.5, 0.7, 2.0), JointLimits("yaw", "rad", 0.8, 1.2, 3.0)),
        sample_period_s=0.01,
        max_duration_s=100.0,
        **kwargs,
    )


@pytest.mark.parametrize(
    "points",
    [
        ((0.0, 0.0), (1.0, 2.0)),
        ((0.0, 0.0), (0.5, 1.0), (1.0, 2.0)),
        ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
        ((0.0, 0.0), (1.0, 2.0), (-0.5, 1.0)),
        ((0.0, 0.0), (0.0, 0.0)),
        ((0.0, 0.0),),
    ],
)
def test_path_derivative_limits_cadence_and_rest_boundaries(points):
    inp = request(points)
    out = parameterize_polyline(inp)
    q, v, a = map(np.asarray, (out.positions, out.velocities, out.accelerations))
    assert np.isfinite(q).all()
    assert out.positions[0] == points[0] and out.positions[-1] == points[-1]
    assert np.diff(out.times_s) == pytest.approx(inp.sample_period_s)
    assert v[[0, -1]] == pytest.approx(0.0)
    assert a[[0, -1]] == pytest.approx(0.0)
    for values, limits in [
        (v, [j.max_velocity for j in inp.limits]),
        (a, [j.max_acceleration for j in inp.limits]),
        (np.diff(a, axis=0) / inp.sample_period_s, [j.max_jerk for j in inp.limits]),
    ]:
        assert np.all(np.abs(values) <= np.asarray(limits) + 1e-8)
    # Verify the actual fixed-rate position samples, including stationary padding.
    padded = np.concatenate([np.repeat(q[:1], 3, axis=0), q, np.repeat(q[-1:], 3, axis=0)])
    for order, name in [(1, "max_velocity"), (2, "max_acceleration"), (3, "max_jerk")]:
        derivative = np.diff(padded, n=order, axis=0) / inp.sample_period_s**order
        assert np.all(np.abs(derivative) <= np.array([getattr(j, name) for j in inp.limits]) + 1e-7)
    for index in out.stop_indices:
        assert np.asarray(out.velocities[index]) == pytest.approx(0.0)
        assert np.asarray(out.accelerations[index]) == pytest.approx(0.0)
    for position in out.positions:
        assert (
            any(_on_segment(position, start, end) for start, end in pairwise(points))
            if len(points) > 1
            else position == points[0]
        )


def _on_segment(point, start, end):
    delta = np.subtract(end, start)
    if not np.any(delta):
        return np.allclose(point, start, atol=1e-12, rtol=0)
    axis = np.argmax(np.abs(delta))
    progress = (point[axis] - start[axis]) / delta[axis]
    return -1e-12 <= progress <= 1 + 1e-12 and np.allclose(
        point, np.asarray(start) + delta * progress, atol=1e-12, rtol=0
    )


def test_collinear_points_do_not_force_stops_but_corners_and_reversals_do():
    straight = parameterize_polyline(request(((0.0, 0.0), (0.5, 1.0), (1.0, 2.0))))
    assert len(straight.stop_indices) == 2
    corner = parameterize_polyline(request(((0.0, 0.0), (1.0, 0.0), (1.0, 1.0))))
    assert len(corner.stop_indices) == 3
    assert corner.positions[corner.stop_indices[1]] == (1.0, 0.0)
    reverse = parameterize_polyline(request(((0.0, 0.0), (1.0, 2.0), (0.0, 0.0))))
    assert len(reverse.stop_indices) == 3


def test_time_stretch_only_slows_reference():
    original = parameterize_polyline(request())
    slow = parameterize_polyline(request(minimum_duration_s=original.duration_s * 2))
    assert slow.duration_s >= original.duration_s * 2
    assert np.max(np.abs(slow.velocities)) <= np.max(np.abs(original.velocities)) / 1.99


@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf"), True])
@pytest.mark.parametrize("field", ["max_velocity", "max_acceleration", "max_jerk"])
def test_invalid_constraints_are_rejected(value, field):
    kwargs = {"max_velocity": 1.0, "max_acceleration": 2.0, "max_jerk": 3.0, field: value}
    with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
        JointLimits("x", "m", **kwargs)


@pytest.mark.parametrize("kwargs", [{"max_samples": 3}, {"max_duration_s": 0.01}])
def test_budget_failure_does_not_relax_limits(kwargs):
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        parameterize_polyline(replace(request(), **kwargs))


def test_positions_axis_shape_and_units_are_explicit():
    with pytest.raises(TrajectoryError, match="POSITION_LIMIT"):
        replace(request(), limits=(JointLimits("x", "m", 1, 1, 1, -0.1, 0.1), request().limits[1]))
    with pytest.raises(TrajectoryError, match="axes"):
        replace(request(), waypoints=((0.0,),))
    with pytest.raises(TrajectoryError, match="unique"):
        replace(request(), limits=(request().limits[0], request().limits[0]))
    with pytest.raises(TrajectoryError, match="position_unit"):
        JointLimits("x", "degrees", 1, 1, 1)
    with pytest.raises(TrajectoryError, match="finite"):
        replace(request(), waypoints=((math.nan, 0.0),))


def test_configuration_is_strict_and_ordered_by_target():
    raw = {
        "nav": {
            "joints": {
                name: {
                    "position_unit": unit,
                    "max_velocity": 1,
                    "max_acceleration": 2,
                    "max_jerk": 3,
                    "stationary_velocity_tolerance": 0.001,
                }
                for name, unit in [("yaw", "rad"), ("x", "m")]
            }
        }
    }
    profile = decode_trajectory_profiles(raw)["nav"]
    assert tuple(j.joint_id for j in profile.ordered_limits(("x", "yaw"), ("m", "rad"))) == ("x", "yaw")
    with pytest.raises(TrajectoryError, match="units"):
        profile.ordered_limits(("x", "yaw"), ("rad", "rad"))
    with pytest.raises(TrajectoryError, match="exactly match"):
        profile.ordered_limits(("x",), ("m",))
    del raw["nav"]["joints"]["x"]["max_jerk"]
    with pytest.raises(TrajectoryError, match="incomplete"):
        decode_trajectory_profiles(raw)


@pytest.mark.parametrize("scale", [1e-200, 1e200])
def test_extreme_coordinates_do_not_erase_corners(scale):
    points = ((0.0, 0.0), (scale, scale), (3 * scale, 4 * scale))
    assert _vertices(points) == list(points)


@pytest.mark.parametrize("points", [((0.0, 0.0), (1.0, 2.0)), ((0.0, 0.0),)])
def test_unrepresentable_sample_count_has_typed_budget_error(points):
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        parameterize_polyline(replace(request(points), sample_period_s=1e-320, minimum_duration_s=1))


def test_missing_backend_has_no_fallback(monkeypatch):
    import fastsim_plugin_mission.trajectory.ruckig as backend

    def unavailable(name):
        assert name == "ruckig"
        raise ModuleNotFoundError(name)

    monkeypatch.setattr(backend.importlib, "import_module", unavailable)
    with pytest.raises(TrajectoryError, match="BACKEND_UNAVAILABLE"):
        parameterize_polyline(request())
