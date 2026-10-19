"""Private C2 joint curves for transfers whose new geometry is recertified.

Unlike ``parameterize_polyline``, this backend changes the supplied geometry.
It interpolates knots with monotone quintic Hermite segments. A moving knot
shares one physical velocity and acceleration between its two segments.
Endpoints, reversals and other knots with no admissible monotone tangent rest.
Each rest-to-rest run is slowed as a whole using analytic Bernstein derivative
hulls, then sampled on the caller's unchanged uniform clock. LINEAR playback
does not inherit the continuous reference's acceleration or jerk guarantees;
all resulting playback segments require separate complete geometry admission.
"""

from __future__ import annotations

import math
import sys
from bisect import bisect_right
from dataclasses import dataclass
from itertools import pairwise

from .model import JointLimits, TimedTrajectory, TrajectoryError, TrajectoryRequest
from .ruckig import _vertices

_Point = tuple[float, ...]
_Controls = tuple[_Point, ...]
_BOUND_SUBDIVISIONS = 3
_SCALE_MARGIN = 1.0 + 64 * math.ulp(1.0)


@dataclass(frozen=True, slots=True)
class _Segment:
    start: _Point
    end: _Point
    span_s: float
    start_velocity: _Point
    end_velocity: _Point
    # Relative coordinates avoid subtracting a large common joint offset while
    # constructing the derivative control polygons.
    controls: _Controls
    derivatives: tuple[_Controls, ...]
    bounds: tuple[_Point, ...]
    start_acceleration: _Point = ()
    end_acceleration: _Point = ()


def _finite(values: _Point, label: str) -> None:
    if not all(math.isfinite(value) for value in values):
        raise TrajectoryError("INVALID_INPUT", f"unrepresentable continuous {label}")


def _derivative(controls: _Controls) -> _Controls:
    degree = len(controls) - 1
    result = tuple(tuple(degree * (b - a) for a, b in zip(left, right, strict=True))
                   for left, right in pairwise(controls))
    for point in result:
        _finite(point, "derivative")
    return result


def _split(controls: _Controls) -> tuple[_Controls, _Controls]:
    left, right = [controls[0]], [controls[-1]]
    while len(controls) > 1:
        controls = tuple(tuple(a / 2 + b / 2 for a, b in zip(first, second, strict=True))
                         for first, second in pairwise(controls))
        left.append(controls[0])
        right.append(controls[-1])
    return tuple(left), tuple(reversed(right))


def _hull_bound(controls: _Controls) -> _Point:
    # Subdivide the derivative polynomial itself: its values keep their
    # original parameter units. No extra factor of two belongs in this bound.
    leaves = [controls]
    for _ in range(_BOUND_SUBDIVISIONS):
        leaves = [child for leaf in leaves for child in _split(leaf)]
    result = []
    for axis in range(len(controls[0])):
        original = max(abs(point[axis]) for point in controls)
        if original == 0:
            result.append(0.0)
            continue
        maximum = max(abs(point[axis]) for leaf in leaves for point in leaf)
        # A degree <=4 derivative polygon crosses at most 4*3 midpoint
        # operations on one subdivision path. Convex midpoint operations do
        # not amplify preceding absolute error. Reserve 128 original-scale
        # ulps for inward rounding, including subnormals, then round outward.
        # Scaling this margin by the original polygon avoids cancellation in
        # a small child hull hiding a much larger input rounding scale.
        outward = math.nextafter(maximum + 128 * math.ulp(original), math.inf)
        if not math.isfinite(outward):
            raise TrajectoryError("INVALID_INPUT", "continuous derivative hull is not representable")
        result.append(outward)
    return tuple(result)


def _evaluate(controls: _Controls, u: float) -> _Point:
    while len(controls) > 1:
        controls = tuple(tuple((1 - u) * a + u * b for a, b in zip(first, second, strict=True))
                         for first, second in pairwise(controls))
    return controls[0]


def _knot_span(delta: _Point, limits: tuple[JointLimits, ...]) -> float:
    ratios = tuple(max(abs(value) / limit.max_velocity,
                       math.sqrt(abs(value)) / math.sqrt(limit.max_acceleration),
                       math.cbrt(abs(value)) / math.cbrt(limit.max_jerk))
                   for value, limit in zip(delta, limits, strict=True))
    _finite(ratios, "knot span")
    span = max(ratios)
    if span <= 0:
        raise TrajectoryError("INVALID_INPUT", "continuous knot span underflowed")
    return span


def _build_segments(points: tuple[_Point, ...], spans: tuple[float, ...]) -> tuple[_Segment, ...]:
    _finite(spans, "knot spans")
    if any(span <= 0 for span in spans):
        raise TrajectoryError("INVALID_INPUT", "continuous knot spans must be positive")
    deltas: list[_Point] = []
    secants: list[_Point] = []
    for (start, end), span in zip(pairwise(points), spans, strict=True):
        delta = tuple(b - a for a, b in zip(start, end, strict=True))
        _finite(delta, "displacement")
        slope = tuple(value / span for value in delta)
        _finite(slope, "secant")
        deltas.append(delta)
        secants.append(slope)
    zero = (0.0,) * len(points[0])
    velocities = [zero]
    for index, (first, second) in enumerate(pairwise(secants)):
        fraction = spans[index] / _sum((spans[index], spans[index + 1]), "neighbor spans")
        w1, w2 = 2 - fraction, 1 + fraction
        values = []
        for a, b in zip(first, second, strict=True):
            if not ((a > 0 and b > 0) or (a < 0 and b < 0)):
                values.append(0.0)
                continue
            smallest = min(abs(a), abs(b))
            # A weighted harmonic slope is second-order accurate on gentle
            # changes. The 1.2 cap leaves room for a monotone acceleration hull.
            magnitude = min(1.2 * smallest, 3 * smallest / (w1 * smallest / abs(a) + w2 * smallest / abs(b)))
            values.append(math.copysign(magnitude, a))
        velocities.append(tuple(values))
    velocities.append(zero)
    accelerations = [zero]
    for index in range(1, len(points) - 1):
        if not any(velocities[index]):
            accelerations.append(zero)
            continue
        values = []
        for axis in range(len(zero)):
            # Orient each neighbor to D>=0. These endpoint acceleration
            # intervals ensure B1<=B2<=D/2<=B3<=B4. Their intersection contains
            # zero because each shared speed is <=1.2 times either secant.
            # Clipping once per knot preserves a shared physical acceleration.
            low, high = -math.inf, math.inf
            for neighbor, is_start in ((index - 1, False), (index, True)):
                axis_delta, span = deltas[neighbor][axis], spans[neighbor]
                if axis_delta == 0:
                    low, high = max(low, 0.0), min(high, 0.0)
                    continue
                sign = math.copysign(1.0, axis_delta)
                speed = sign * velocities[index][axis]
                distance = abs(axis_delta)
                if is_start:
                    lower = -4 * speed / span
                    upper = 10 * (distance / span / span) - 8 * speed / span
                else:
                    lower = -10 * (distance / span / span) + 8 * speed / span
                    upper = 4 * speed / span
                lower, upper = (lower, upper) if sign > 0 else (-upper, -lower)
                low, high = max(low, lower), min(high, upper)
            if not low <= 0 <= high:
                raise TrajectoryError("INVALID_INPUT", "continuous acceleration hull is not representable")
            estimate = (2 * (secants[index][axis] - secants[index - 1][axis])
                        / _sum((spans[index - 1], spans[index]), "neighbor spans"))
            values.append(min(high, max(low, estimate)) * (1 - 64 * math.ulp(1.0)))
        acceleration = tuple(values)
        _finite(acceleration, "knot acceleration")
        accelerations.append(acceleration)
    accelerations.append(zero)
    segments: list[_Segment] = []
    for index, (start, end) in enumerate(pairwise(points)):
        span, delta = spans[index], deltas[index]
        first, last = velocities[index:index + 2]
        first_a, last_a = accelerations[index:index + 2]
        incoming = tuple((span / 5) * value for value in first)
        outgoing = tuple((span / 5) * value for value in last)
        controls: _Controls = (
            zero, incoming,
            tuple(2 * value + (span * acceleration) * (span / 20)
                  for value, acceleration in zip(incoming, first_a, strict=True)),
            tuple(value - 2 * tangent + (span * acceleration) * (span / 20)
                  for value, tangent, acceleration in zip(delta, outgoing, last_a, strict=True)),
            tuple(value - tangent for value, tangent in zip(delta, outgoing, strict=True)), delta,
        )
        for axis in range(len(zero)):
            axis_controls = tuple(point[axis] for point in controls)
            _finite(axis_controls, "position controls")
            sign = -1 if delta[axis] < 0 else 1
            if any(sign * a > sign * b for a, b in pairwise(axis_controls)):
                raise TrajectoryError("INVALID_INPUT", "continuous position hull lost monotonicity")
        derivatives: list[_Controls] = []
        current: _Controls = controls
        for _ in range(3):
            current = _derivative(current)
            derivatives.append(current)
        segments.append(_Segment(start, end, span, first, last, controls, tuple(derivatives),
                                 tuple(_hull_bound(level) for level in derivatives), first_a, last_a))
    return tuple(segments)


def _required_span(segment: _Segment, limits: tuple[JointLimits, ...]) -> float:
    result = 0.0
    for order, bounds in enumerate(segment.bounds, 1):
        for bound, limit in zip(bounds, limits, strict=True):
            if bound:
                allowed = (limit.max_velocity, limit.max_acceleration, limit.max_jerk)[order - 1]
                value = (math.log(bound) - math.log(allowed)) / order
                if value > math.log(sys.float_info.max):
                    raise TrajectoryError("BUDGET_EXCEEDED", "continuous span cannot be represented")
                result = max(result, math.exp(value))
    return result


def _score(segments: tuple[_Segment, ...], limits: tuple[JointLimits, ...]) -> float:
    # Search may rescue an initially over-budget curve. The original request
    # budget is enforced on the selected and aligned output, not on proposals.
    return _sum(tuple(_minimum_duration(run, limits, sys.float_info.max) for run in _rest_runs(segments)),
                "candidate duration")


def _make_segments(request: TrajectoryRequest) -> tuple[_Segment, ...]:
    # Exact rational collinearity preserves the supplied geometric polyline;
    # this is not epsilon-based removal of small non-collinear spans.
    points = tuple(_vertices(request.waypoints))
    if len(points) < 2:
        return ()
    spans = tuple(_knot_span(tuple(b - a for a, b in zip(first, last, strict=True)), request.limits)
                  for first, last in pairwise(points))
    result = _build_segments(points, spans)
    score = _score(result, request.limits)
    # Three bounded rounds, ten proposals each (at most 31 builds initially).
    # Eight local proposals plus two complete violation-field proposals avoid
    # merely moving a limiting jerk spike into its adjacent segment.
    # Each proposal is
    # rebuilt with shared derivatives and admitted by complete analytic hulls.
    # A local change is retained only if the certified run duration decreases.
    for _ in range(3):
        ratios = tuple(_required_span(segment, request.limits) / span
                       for segment, span in zip(result, spans, strict=True))
        _finite(ratios, "timing ratios")
        top = sorted(range(len(spans)), key=lambda index: ratios[index], reverse=True)[:2]
        winner: tuple[tuple[float, ...], tuple[_Segment, ...]] | None = None
        best = score
        proposals: list[tuple[float, ...]] = []
        for index in top:
            for radius in (0, 1):
                for factor in (1.5, 3.0):
                    proposal = list(spans)
                    for neighbor in range(max(0, index - radius), min(len(spans), index + radius + 1)):
                        proposal[neighbor] *= factor
                    proposals.append(tuple(proposal))
        target = max(ratios) / 2
        for exponent in (0.5, 1.0):
            proposals.append(tuple(span * max(1.0, (ratio / target) ** exponent)
                                   for span, ratio in zip(spans, ratios, strict=True)))
        for candidate_spans in proposals:
            try:
                candidate = _build_segments(points, candidate_spans)
                candidate_score = _score(candidate, request.limits)
            except TrajectoryError:
                continue
            if candidate_score < best * (1 - 1e-10):
                best, winner = candidate_score, (candidate_spans, candidate)
        if winner is None:
            break
        spans, result = winner
        score = best
    return result


def _rest_runs(segments: tuple[_Segment, ...]) -> tuple[tuple[_Segment, ...], ...]:
    runs: list[tuple[_Segment, ...]] = []
    current: list[_Segment] = []
    for segment in segments:
        current.append(segment)
        if not any(segment.end_velocity):
            runs.append(tuple(current))
            current = []
    if current:
        raise TrajectoryError("INVALID_INPUT", "continuous path has no stationary endpoint")
    return tuple(runs)


def _sum(values: list[float] | tuple[float, ...], label: str) -> float:
    try:
        result = math.fsum(values)
    except OverflowError as error:
        raise TrajectoryError("BUDGET_EXCEEDED", f"continuous {label} overflowed") from error
    if not math.isfinite(result):
        raise TrajectoryError("BUDGET_EXCEEDED", f"continuous {label} is not finite")
    return result


def _minimum_duration(run: tuple[_Segment, ...], limits: tuple[JointLimits, ...], maximum: float) -> float:
    base = _sum(tuple(segment.span_s for segment in run), "run duration")
    duration = 0.0
    for segment in run:
        for order, bounds in enumerate(segment.bounds, 1):
            for bound, limit in zip(bounds, limits, strict=True):
                if bound == 0:
                    continue
                allowed = (limit.max_velocity, limit.max_acceleration, limit.max_jerk)[order - 1]
                # D/base is the common dilation of every knot span in this run.
                # Logs avoid overflowing a pre-dilation bound such as B/h**3.
                log_duration = (math.log(base) - math.log(segment.span_s)
                                + (math.log(bound) - math.log(allowed)) / order)
                if log_duration > math.log(maximum):
                    raise TrajectoryError("BUDGET_EXCEEDED", "continuous derivative limits exceed duration budget")
                duration = max(duration, math.exp(log_duration) * _SCALE_MARGIN)
    return duration


def _tick_count(duration: float, request: TrajectoryRequest) -> int:
    ratio = duration / request.sample_period_s
    if not math.isfinite(ratio) or ratio > request.max_samples - 1:
        raise TrajectoryError("BUDGET_EXCEEDED", "continuous sampling exceeds max_samples")
    ticks = max(1, math.ceil(ratio))
    if ticks * request.sample_period_s < duration:
        ticks += 1
    return ticks


def _run_spans(run: tuple[_Segment, ...], duration: float) -> tuple[float, ...]:
    base = _sum(tuple(segment.span_s for segment in run), "run duration")
    spans = tuple(duration * (segment.span_s / base) for segment in run)
    if any(not math.isfinite(span) or span <= 0 for span in spans):
        raise TrajectoryError("INVALID_INPUT", "continuous playback span is not representable")
    return spans


def _within_limits(run: tuple[_Segment, ...], duration: float, limits: tuple[JointLimits, ...]) -> bool:
    for segment, span in zip(run, _run_spans(run, duration), strict=True):
        for order, bounds in enumerate(segment.bounds, 1):
            for bound, limit in zip(bounds, limits, strict=True):
                allowed = (limit.max_velocity, limit.max_acceleration, limit.max_jerk)[order - 1]
                value = bound
                for _ in range(order):
                    value /= span
                if not math.isfinite(value) or value > allowed:
                    return False
    return True


def _at(segment: _Segment, u: float, duration: float) -> tuple[_Point, _Point, _Point]:
    zero = (0.0,) * len(segment.start)
    if u <= 0:
        scale = segment.span_s / duration
        acceleration = segment.start_acceleration or zero
        return (segment.start, tuple(value * scale for value in segment.start_velocity),
                tuple(value * scale * scale for value in acceleration))
    if u >= 1:
        scale = segment.span_s / duration
        acceleration = segment.end_acceleration or zero
        return (segment.end, tuple(value * scale for value in segment.end_velocity),
                tuple(value * scale * scale for value in acceleration))
    position = tuple(a + b for a, b in zip(segment.start, _evaluate(segment.controls, u), strict=True))
    velocity = tuple(value / duration for value in _evaluate(segment.derivatives[0], u))
    acceleration = tuple(value / duration / duration for value in _evaluate(segment.derivatives[1], u))
    for values in (position, velocity, acceleration):
        _finite(values, "sample")
    return position, velocity, acceleration


def _parameterize_continuous(request: TrajectoryRequest) -> TimedTrajectory:
    """Build a new monotone C2 curve; callers must recertify its LINEAR samples.

    There is no geometric fallback to the old polyline and no relaxation of
    limits or budgets. Unwrapped angular inputs remain unwrapped. The sampling
    period changes the output grid, not the continuous derivative constraints.
    """
    if type(request) is not TrajectoryRequest:
        raise TrajectoryError("INVALID_INPUT", "request must be TrajectoryRequest")
    segments = _make_segments(request)
    runs = _rest_runs(segments)
    minima = [_minimum_duration(run, request.limits, request.max_duration_s) for run in runs]
    minimum = _sum(minima, "minimum duration")
    if minimum > request.max_duration_s:
        raise TrajectoryError("BUDGET_EXCEEDED", "continuous minimum duration exceeds max_duration_s")
    if not runs:
        ticks = _tick_count(request.minimum_duration_s, request)
        if ticks + 1 > request.max_samples or ticks * request.sample_period_s > request.max_duration_s:
            raise TrajectoryError("BUDGET_EXCEEDED", "continuous hold exceeds sampling or duration budget")
        zero = (0.0,) * len(request.limits)
        return TimedTrajectory(
            tuple(limit.joint_id for limit in request.limits), tuple(limit.position_unit for limit in request.limits),
            tuple(index * request.sample_period_s for index in range(ticks + 1)),
            (request.waypoints[0],) * (ticks + 1), (zero,) * (ticks + 1), (zero,) * (ticks + 1),
            (0, ticks), backend="quintic-continuous/1",
        )
    stretch = max(1.0, request.minimum_duration_s / minimum)
    counts: list[int] = []
    for run, duration in zip(runs, minima, strict=True):
        ticks = _tick_count(duration * stretch, request)
        # A final check of the actual aligned time, rather than a sampled
        # derivative estimate, guards floating-point time-scaling roundoff.
        if not _within_limits(run, ticks * request.sample_period_s, request.limits):
            ticks += 1
        if not _within_limits(run, ticks * request.sample_period_s, request.limits):
            raise TrajectoryError("INVALID_INPUT", "continuous derivative bound is not representable")
        counts.append(ticks)
    count = sum(counts)
    if count + 1 > request.max_samples or count * request.sample_period_s > request.max_duration_s:
        raise TrajectoryError("BUDGET_EXCEEDED", "continuous trajectory exceeds sampling or duration budget")
    zero = (0.0,) * len(request.limits)
    positions, velocities, accelerations = [segments[0].start], [zero], [zero]
    stops = [0]
    for run, ticks in zip(runs, counts, strict=True):
        duration = ticks * request.sample_period_s
        spans = _run_spans(run, duration)
        knots = [0.0]
        for span in spans:
            knots.append(knots[-1] + span)
        knots[-1] = duration
        if any(first >= second for first, second in pairwise(knots)):
            raise TrajectoryError("INVALID_INPUT", "continuous playback knots are not representable")
        for tick in range(1, ticks + 1):
            if tick == ticks:
                position, velocity, acceleration = run[-1].end, zero, zero
            else:
                time = tick * request.sample_period_s
                index = min(len(run) - 1, bisect_right(knots, time) - 1)
                u = (time - knots[index]) / spans[index]
                position, velocity, acceleration = _at(run[index], u, spans[index])
            for value, limit in zip(position, request.limits, strict=True):
                if (limit.min_position is not None and value < limit.min_position) or (
                    limit.max_position is not None and value > limit.max_position
                ):
                    raise TrajectoryError("POSITION_LIMIT", "continuous sample exceeds joint position limits")
            positions.append(position)
            velocities.append(velocity)
            accelerations.append(acceleration)
        stops.append(len(positions) - 1)
    return TimedTrajectory(
        tuple(limit.joint_id for limit in request.limits), tuple(limit.position_unit for limit in request.limits),
        tuple(index * request.sample_period_s for index in range(count + 1)), tuple(positions), tuple(velocities),
        tuple(accelerations), tuple(stops), backend="quintic-continuous/1",
    )
