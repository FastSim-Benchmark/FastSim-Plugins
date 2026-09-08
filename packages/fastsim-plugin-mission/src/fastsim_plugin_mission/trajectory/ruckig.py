"""Local Ruckig scalar time laws preserve the exact supplied joint polyline."""

from __future__ import annotations

import importlib
import math
from fractions import Fraction
from itertools import pairwise
from typing import Any

from .model import TimedTrajectory, TrajectoryError, TrajectoryRequest


def _vertices(points: tuple[tuple[float, ...], ...]) -> list[tuple[float, ...]]:
    result: list[tuple[float, ...]] = []
    for point in points:
        if result and point == result[-1]:
            continue
        if len(result) >= 2:
            first = tuple(b - a for a, b in zip(result[-2], result[-1], strict=True))
            second = tuple(b - a for a, b in zip(result[-1], point, strict=True))
            axis = max(range(len(first)), key=lambda i: abs(first[i]))
            # Fast candidate filter, followed by exact rational differences so
            # floating-point overflow/underflow cannot erase a genuine corner.
            if first[axis] * second[axis] > 0 and all(
                a * second[axis] == b * first[axis] for a, b in zip(first, second, strict=True)
            ):
                exact_first = tuple(Fraction(b) - Fraction(a) for a, b in zip(result[-2], result[-1], strict=True))
                exact_second = tuple(Fraction(b) - Fraction(a) for a, b in zip(result[-1], point, strict=True))
                if all(
                    a * exact_second[axis] == b * exact_first[axis]
                    for a, b in zip(exact_first, exact_second, strict=True)
                ):
                    result.pop()
        result.append(point)
    return result


def parameterize_polyline(request: TrajectoryRequest) -> TimedTrajectory:
    """Generate a bounded, uniformly sampled, jerk-limited reference.

    q(s) = start + delta*s on each straight run. Each scalar limit is the
    minimum of its participating joint limits divided by abs(delta). Corners
    have zero velocity and acceleration; no moving start state is assumed.
    Cadence alignment only slows a segment and cannot increase derivatives.
    The continuous reference is C2; position-only linear playback is an
    approximation and does not inherit continuous jerk guarantees.
    """
    if type(request) is not TrajectoryRequest:
        raise TrajectoryError("INVALID_INPUT", "request must be TrajectoryRequest")
    try:
        backend = importlib.import_module("ruckig")
    except ImportError as error:
        raise TrajectoryError("BACKEND_UNAVAILABLE", "install fastsim-plugin-mission[navigation]") from error
    points = _vertices(request.waypoints)
    dt = request.sample_period_s
    zero = (0.0,) * len(request.limits)
    profiles: list[tuple[tuple[float, ...], tuple[float, ...], Any]] = []
    for start, end in pairwise(points):
        delta = tuple(b - a for a, b in zip(start, end, strict=True))
        active = [(abs(value), limit) for value, limit in zip(delta, request.limits, strict=True) if value != 0]
        inp = backend.InputParameter(1)
        inp.current_position = [0.0]
        inp.current_velocity = [0.0]
        inp.current_acceleration = [0.0]
        inp.target_position = [1.0]
        inp.target_velocity = [0.0]
        inp.target_acceleration = [0.0]
        inp.max_velocity = [min(limit.max_velocity / distance for distance, limit in active)]
        inp.max_acceleration = [min(limit.max_acceleration / distance for distance, limit in active)]
        inp.max_jerk = [min(limit.max_jerk / distance for distance, limit in active)]
        if not all(math.isfinite(v[0]) and v[0] > 0 for v in (inp.max_velocity, inp.max_acceleration, inp.max_jerk)):
            raise TrajectoryError("INVALID_INPUT", "joint displacement produces unrepresentable scalar limits")
        trajectory = backend.Trajectory(1)
        try:
            result = backend.Ruckig(1).calculate(inp, trajectory)
        except backend.RuckigError as error:
            raise TrajectoryError("BACKEND_FAILED", str(error)) from error
        if result not in (backend.Result.Working, backend.Result.Finished):
            raise TrajectoryError("BACKEND_FAILED", f"Ruckig result: {result}")
        if not math.isfinite(trajectory.duration) or trajectory.duration <= 0:
            raise TrajectoryError("BACKEND_FAILED", "invalid scalar duration")
        profiles.append((start, end, trajectory))
    minimum = sum(profile.duration for _, _, profile in profiles)
    if not math.isfinite(minimum) or minimum > request.max_duration_s:
        raise TrajectoryError("BUDGET_EXCEEDED", "minimum trajectory duration exceeds max_duration_s")
    durations = [
        max(profile.duration, (profile.duration / minimum) * request.minimum_duration_s) for _, _, profile in profiles
    ] or [request.minimum_duration_s]
    ticks = []
    for duration in durations:
        ratio = duration / dt
        if not math.isfinite(ratio) or ratio > request.max_samples - 1:
            raise TrajectoryError("BUDGET_EXCEEDED", "sampling exceeds max_samples")
        ticks.append(max(1, math.ceil(ratio)))
    count = sum(ticks)
    if count + 1 > request.max_samples or count * dt > request.max_duration_s:
        raise TrajectoryError(
            "BUDGET_EXCEEDED", "trajectory exceeds max_samples or max_duration_s; limits were not relaxed"
        )
    positions = [points[0]]
    velocities = [zero]
    accelerations = [zero]
    stops = [0]
    if not profiles:
        positions.extend([points[0]] * count)
        velocities.extend([zero] * count)
        accelerations.extend([zero] * count)
        stops.append(count)
    for (start, end, profile), tick_count in zip(profiles, ticks, strict=bool(profiles)):
        duration = tick_count * dt
        scale = profile.duration / duration
        delta = tuple(b - a for a, b in zip(start, end, strict=True))
        for tick in range(1, tick_count + 1):
            if tick == tick_count:
                positions.append(end)
                velocities.append(zero)
                accelerations.append(zero)
            else:
                q, v, a = profile.at_time(tick * dt * scale)
                if not all(math.isfinite(value) for value in (q[0], v[0], a[0])) or not -1e-12 <= q[0] <= 1 + 1e-12:
                    raise TrajectoryError("BACKEND_FAILED", "scalar trajectory leaves its segment")
                positions.append(tuple(origin + step * q[0] for origin, step in zip(start, delta, strict=True)))
                velocities.append(tuple(step * v[0] * scale for step in delta))
                accelerations.append(tuple(step * a[0] * scale**2 for step in delta))
        stops.append(len(positions) - 1)
    return TimedTrajectory(
        tuple(limit.joint_id for limit in request.limits),
        tuple(limit.position_unit for limit in request.limits),
        tuple(index * dt for index in range(count + 1)),
        tuple(positions),
        tuple(velocities),
        tuple(accelerations),
        tuple(stops),
    )
