from __future__ import annotations

import math
from dataclasses import replace
from itertools import pairwise

import numpy as np
import pytest

from fastsim_plugin_mission.trajectory import JointLimits, TrajectoryError, TrajectoryRequest, parameterize_polyline
from fastsim_plugin_mission.trajectory._continuous import (
    _at,
    _build_segments,
    _evaluate,
    _hull_bound,
    _knot_span,
    _make_segments,
    _parameterize_continuous,
    _rest_runs,
    _run_spans,
    _score,
    _within_limits,
)


def request(points=((0.0, 0.0), (1.0, 0.3), (1.8, 1.2), (2.8, 1.8)), **kwargs):
    return TrajectoryRequest(
        waypoints=points,
        limits=(JointLimits("x", "m", 0.7, 1.1, 3.0), JointLimits("yaw", "rad", 0.9, 1.4, 4.0)),
        sample_period_s=0.02,
        max_duration_s=100.0,
        **kwargs,
    )


def test_noncollinear_monotone_knots_share_nonzero_velocity_and_acceleration():
    inp = request()
    segments = _make_segments(inp)
    assert len(segments) == 3 and len(_rest_runs(segments)) == 1
    assert any(a != b for a, b in zip(segments[0].end_velocity, segments[1].end_velocity, strict=True))
    for first, second in pairwise(segments):
        assert any(first.end_velocity)
        left = _at(first, 1.0, first.span_s)
        right = _at(second, 0.0, second.span_s)
        assert left[0] == right[0]
        assert left[1] == pytest.approx(right[1])
        assert left[2] == pytest.approx(right[2])
        assert _evaluate(first.derivatives[1], 1.0) == pytest.approx(
            tuple(value * first.span_s ** 2 for value in left[2]), abs=1e-11)
        assert _evaluate(second.derivatives[1], 0.0) == pytest.approx(
            tuple(value * second.span_s ** 2 for value in right[2]), abs=1e-11)
    assert any(any(segment.end_acceleration) for segment in segments[:-1])
    out = _parameterize_continuous(inp)
    assert out.backend == "quintic-continuous/1"
    assert out.stop_indices == (0, len(out.times_s) - 1)
    assert out.positions[0] == inp.waypoints[0] and out.positions[-1] == inp.waypoints[-1]
    assert np.diff(out.times_s) == pytest.approx(inp.sample_period_s)
    assert np.any(np.abs(np.asarray(out.velocities)[1:-1]) > 0)


@pytest.mark.parametrize(
    "points",
    [
        ((0.0, 0.0), (0.2, 0.1), (1.0, 0.5)),
        ((0.0, 0.0), (1.0, 0.3), (1.8, 1.2)),
        ((0.0, 0.0), (-1.0, -0.3), (-1.8, -1.2)),
        ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
        ((0.0, 0.0), (1.0, 0.3), (0.2, 0.1)),
    ],
)
def test_position_hulls_and_analytic_derivative_bounds(points):
    inp = request(points)
    for segment in _make_segments(inp):
        for axis in range(len(inp.limits)):
            values = tuple(point[axis] for point in segment.controls)
            assert min(values) >= min(0.0, segment.end[axis] - segment.start[axis])
            assert max(values) <= max(0.0, segment.end[axis] - segment.start[axis])
            sign = -1 if segment.end[axis] < segment.start[axis] else 1
            assert all(sign * a <= sign * b for a, b in pairwise(values))
        for order, controls in enumerate(segment.derivatives):
            actual = np.asarray([_evaluate(controls, float(u)) for u in np.linspace(0.0, 1.0, 101)])
            assert np.all(np.abs(actual) <= np.asarray(segment.bounds[order]) + 1e-12)


def test_rest_to_rest_quintic_has_known_analytic_velocity_and_jerk_hulls():
    inp = TrajectoryRequest(((0.0,), (1.0,)), (JointLimits("j", "rad", 1.0, 2.0, 3.0),), 0.01, 100.0)
    segment, = _make_segments(inp)
    # q(u)=10u**3-15u**4+6u**5, max q'=15/8 and max |q'''|=60.
    assert segment.bounds[0] == pytest.approx((15 / 8,))
    assert segment.bounds[2] == pytest.approx((60.0,))
    out = _parameterize_continuous(inp)
    assert out.duration_s >= (60 / inp.limits[0].max_jerk) ** (1 / 3)


@pytest.mark.parametrize("magnitude", [1.0, 1e100, math.ulp(0.0)])
def test_subdivision_hull_rounds_outward_without_inventing_motion_on_zero_axis(magnitude):
    bound = _hull_bound(((0.0, magnitude), (0.0, -magnitude), (0.0, magnitude)))
    assert bound[0] == 0.0
    assert bound[1] > magnitude + 128 * math.ulp(magnitude)


@pytest.mark.parametrize(
    "points",
    [
        ((0.0, 0.0), (1.0, 0.3), (1.8, 1.2), (2.8, 1.8)),
        ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
        ((0.0, 0.0), (1.0, 0.3), (0.2, 0.1)),
    ],
)
def test_uniform_samples_obey_derivative_limits_including_rest_padding(points):
    inp = request(points)
    out = _parameterize_continuous(inp)
    assert np.isfinite(np.asarray(out.positions)).all()
    assert np.asarray(out.velocities)[[0, -1]] == pytest.approx(0.0)
    assert np.asarray(out.accelerations)[[0, -1]] == pytest.approx(0.0)
    for index in out.stop_indices:
        assert out.velocities[index] == (0.0, 0.0)
        assert out.accelerations[index] == (0.0, 0.0)
    positions = np.asarray(out.positions)
    padded = np.concatenate([np.repeat(positions[:1], 3, axis=0), positions,
                             np.repeat(positions[-1:], 3, axis=0)])
    for order, field in [(1, "max_velocity"), (2, "max_acceleration"), (3, "max_jerk")]:
        difference = np.diff(padded, n=order, axis=0) / inp.sample_period_s ** order
        assert np.all(np.abs(difference) <= np.asarray([getattr(limit, field) for limit in inp.limits]) + 1e-7)
    runs = _rest_runs(_make_segments(inp))
    for run, first, last in zip(runs, out.stop_indices, out.stop_indices[1:], strict=False):
        duration = (last - first) * inp.sample_period_s
        assert _within_limits(run, duration, inp.limits)
        for segment, span in zip(run, _run_spans(run, duration), strict=True):
            for u in np.linspace(0.0, 1.0, 21):
                _, velocity, acceleration = _at(segment, float(u), span)
                assert np.all(np.abs(velocity) <= np.asarray([limit.max_velocity for limit in inp.limits]) + 1e-12)
                assert np.all(np.abs(acceleration)
                              <= np.asarray([limit.max_acceleration for limit in inp.limits]) + 1e-12)


def test_necessary_reversal_stops_land_on_uniform_grid_without_skipping_knots():
    inp = request(((0.0, 0.0), (0.17, 0.31), (-0.23, -0.12), (0.7, 0.9)))
    out = _parameterize_continuous(inp)
    assert len(out.stop_indices) == len(inp.waypoints)
    assert tuple(out.positions[index] for index in out.stop_indices) == inp.waypoints
    assert all(index * inp.sample_period_s == out.times_s[index] for index in out.stop_indices)
    assert np.diff(out.times_s) == pytest.approx(inp.sample_period_s)


def test_axis_box_right_angle_requires_a_stop_but_one_reversing_axis_need_not_stop_all_axes():
    corner = request(((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)))
    assert len(_parameterize_continuous(corner).stop_indices) == 3
    partial = request(((0.0, 0.0), (1.0, 1.0), (0.0, 2.0)))
    segments = _make_segments(partial)
    assert segments[0].end_velocity[0] == 0.0
    assert segments[0].end_velocity[1] > 0.0
    assert len(_parameterize_continuous(partial).stop_indices) == 2


def test_flat_neighbor_forces_that_axis_shared_acceleration_to_zero():
    inp = request(((0.0, 0.1), (0.0, 0.4), (0.3, 0.9)))
    first, second = _make_segments(inp)
    assert first.end_velocity[0] == second.start_velocity[0] == 0.0
    assert first.end_acceleration[0] == second.start_acceleration[0] == 0.0
    assert first.end_velocity[1] > 0.0


def test_nonuniform_straight_microspan_does_not_dilate_the_entire_path_unboundedly():
    points = tuple((value, 2 * value) for value in (0.0, 1e-9, 0.01, 0.1, 0.4, 0.7, 1.0))
    inp = request(points)
    output = _parameterize_continuous(inp)
    endpoint = _parameterize_continuous(replace(inp, waypoints=(points[0], points[-1])))
    assert output.stop_indices == (0, len(output.times_s) - 1)
    assert output == endpoint


def test_nonuniform_curved_path_removes_stops_and_improves_rest_at_every_corner():
    points = tuple((value, value * value) for value in ((index / 19) ** 2.5 for index in range(20)))
    inp = request(points)
    output, legacy = _parameterize_continuous(inp), parameterize_polyline(inp)
    assert len(output.stop_indices) == 2 < len(legacy.stop_indices)
    assert output.duration_s < 0.8 * legacy.duration_s


def test_coordinate_search_is_bounded_and_can_rescue_initial_duration_budget(monkeypatch):
    import fastsim_plugin_mission.trajectory._continuous as backend

    points = tuple((value, value * value) for value in ((index / 19) ** 2.5 for index in range(20)))
    inp = request(points)
    spans = tuple(_knot_span(tuple(b - a for a, b in zip(first, second, strict=True)), inp.limits)
                  for first, second in pairwise(points))
    before = _score(_build_segments(points, spans), inp.limits)
    output = _parameterize_continuous(inp)
    assert output.duration_s < before
    calls = 0
    original = backend._build_segments

    def counted(*args):
        nonlocal calls
        calls += 1
        return original(*args)

    monkeypatch.setattr(backend, "_build_segments", counted)
    rescued = _parameterize_continuous(replace(inp, max_duration_s=(before + output.duration_s) / 2))
    assert rescued == output
    assert calls <= 31


def test_constant_axis_is_exactly_held_and_unwrapped_angles_are_not_wrapped():
    inp = request(((0.4, 3.0), (0.4, 3.4), (0.4, 4.0)))
    out = _parameterize_continuous(inp)
    assert all(point[0] == 0.4 for point in out.positions)
    assert all(point[0] == 0.0 for point in (*out.velocities, *out.accelerations))
    assert out.positions[-1][1] == 4.0 > math.pi
    assert all(a[1] <= b[1] for a, b in pairwise(out.positions))


@pytest.mark.parametrize("points", [((0.4, 0.3),), ((0.4, 0.3), (0.4, 0.3))])
def test_stationary_path_is_a_bounded_hold(points):
    inp = request(points, minimum_duration_s=0.15)
    out = _parameterize_continuous(inp)
    assert 0.15 <= out.duration_s < 0.15 + inp.sample_period_s
    assert all(point == points[0] for point in out.positions)
    assert all(point == (0.0, 0.0) for point in (*out.velocities, *out.accelerations))
    assert out.stop_indices == (0, len(out.times_s) - 1)


def test_duplicate_knots_do_not_add_artificial_stops_or_duration():
    plain = request(((0.0, 0.0), (1.0, 0.3), (1.8, 1.2)))
    repeated = replace(plain, waypoints=((0.0, 0.0), (0.0, 0.0), (1.0, 0.3), (1.0, 0.3), (1.8, 1.2)))
    assert _parameterize_continuous(repeated) == _parameterize_continuous(plain)


def test_position_limits_hold_between_knots_without_clipping():
    inp = request(((0.0, 0.0), (1.0, 0.3), (0.2, 0.9)))
    inp = replace(inp, limits=(replace(inp.limits[0], min_position=0.0, max_position=1.0),
                               replace(inp.limits[1], min_position=0.0, max_position=0.9)))
    out = _parameterize_continuous(inp)
    assert all(0.0 <= first <= 1.0 and 0.0 <= second <= 0.9 for first, second in out.positions)
    with pytest.raises(TrajectoryError, match="POSITION_LIMIT"):
        replace(inp, waypoints=((0.0, 0.0), (1.001, 0.3)))


def test_sampling_more_densely_does_not_shorten_the_continuous_time_law():
    coarse = replace(request(), sample_period_s=0.04)
    fine = replace(coarse, sample_period_s=0.01)
    first, second = _parameterize_continuous(coarse), _parameterize_continuous(fine)
    assert abs(first.duration_s - second.duration_s) < coarse.sample_period_s + 1e-12
    assert len(second.positions) > len(first.positions)


def test_minimum_duration_only_slows_each_rest_to_rest_run():
    inp = request(((0.0, 0.0), (0.4, 0.2), (0.9, 0.7)))
    original = _parameterize_continuous(inp)
    slow = _parameterize_continuous(replace(inp, minimum_duration_s=original.duration_s * 2))
    assert slow.duration_s >= original.duration_s * 2
    assert np.max(np.abs(slow.velocities)) <= np.max(np.abs(original.velocities)) / 1.99


@pytest.mark.parametrize("kwargs", [{"max_samples": 2}, {"max_duration_s": 0.01}])
def test_budget_rejection_does_not_relax_limits(kwargs):
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        _parameterize_continuous(replace(request(), **kwargs))


def test_hold_cannot_escape_duration_or_sample_budget():
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        _parameterize_continuous(replace(request(((0.0, 0.0),)), max_duration_s=0.001))
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        _parameterize_continuous(replace(request(((0.0, 0.0),)), minimum_duration_s=1.0, max_samples=2))


@pytest.mark.parametrize("value", [object(), None, {"waypoints": ((0.0,),)}])
def test_non_request_input_has_typed_error(value):
    with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
        _parameterize_continuous(value)


def test_unrepresentable_displacement_is_rejected_before_sampling():
    inp = request(((-1e308, 0.0), (1e308, 0.0)))
    with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
        _parameterize_continuous(inp)


def test_old_public_polyline_contract_and_exports_remain_distinct():
    import fastsim_plugin_mission.trajectory as public

    inp = request(((0.0, 0.0), (1.0, 0.3), (1.8, 1.2)))
    old, new = parameterize_polyline(inp), _parameterize_continuous(inp)
    assert old.backend == "ruckig-scalar-polyline/1"
    assert len(old.stop_indices) == 3 and len(new.stop_indices) == 2
    assert not hasattr(public, "_parameterize_continuous")
