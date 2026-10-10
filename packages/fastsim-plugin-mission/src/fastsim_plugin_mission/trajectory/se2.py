"""Time laws for analytic SE(2) primitives, including curvature derivatives."""

from __future__ import annotations

import importlib
import math
from bisect import bisect_right
from dataclasses import dataclass, replace
from itertools import pairwise

from . import bezier
from .model import JointLimits, TimedTrajectory, TrajectoryError, TrajectoryRequest, finite
from .ruckig import parameterize_polyline


class _SamplingBudgetExceeded(TrajectoryError):
    """Internal distinction between reference frame and duration exhaustion."""


@dataclass(frozen=True, slots=True)
class SE2Segment:
    start: tuple[float, float, float]
    length: float
    curvature: float
    rotation: float
    sample_count: int
    control_points: bezier.Points = ()

    def __post_init__(self) -> None:
        if type(self.start) is not tuple or len(self.start) != 3:
            raise TrajectoryError("INVALID_INPUT", "SE2 segment start must have three axes")
        for value in (*self.start, self.length, self.curvature, self.rotation):
            finite(value, "SE2 geometry")
        if type(self.control_points) is not tuple:
            raise TrajectoryError("INVALID_INPUT", "Bezier control points must be a tuple")
        if self.control_points:
            if len(self.control_points) != 8 or self.rotation or not self.length or self.curvature:
                raise TrajectoryError("INVALID_INPUT", "Bezier translation requires eight control points")
            for point in self.control_points:
                if type(point) is not tuple or len(point) != 2:
                    raise TrajectoryError("INVALID_INPUT", "Bezier control points require x/y pairs")
                for value in point:
                    finite(value, "Bezier control point")
            if any(abs(a - b) > 1e-7 for a, b in zip(self.control_points[0], self.start[:2], strict=True)):
                raise TrajectoryError("INVALID_INPUT", "Bezier origin differs from segment start")
            axis = (math.cos(self.start[2]), math.sin(self.start[2]))
            direction = 1 if self.length > 0 else -1
            if min(bezier.dot(v, axis) * direction for v in bezier.derivative(self.control_points)) <= 1e-12:
                raise TrajectoryError("INVALID_INPUT", "Bezier blend must retain a forward tangent hemisphere")
            if abs(self.position(0)[2] - self.start[2]) > 1e-7:
                raise TrajectoryError("INVALID_INPUT", "Bezier tangent differs from segment heading")
            bezier.bounds(self.control_points)
        finite(self.angle, "SE2 angle")
        if type(self.sample_count) is not int or not 1 <= self.sample_count <= 65536:
            raise TrajectoryError("INVALID_INPUT", "SE2 segment sample_count must be in [1, 65536]")
        if self.rotation and (self.length or self.curvature):
            raise TrajectoryError("INVALID_INPUT", "in-place rotation cannot also translate")
        if not self.rotation and not self.length:
            raise TrajectoryError("INVALID_INPUT", "zero-motion segments must be omitted")

    @property
    def angle(self) -> float:
        return self.rotation if self.rotation else self.length * self.curvature

    def position(self, progress: float) -> tuple[float, float, float]:
        if self.control_points:
            return bezier.geometry(self.control_points, progress, self.start[2], self.length < 0)[0]
        x, y, yaw = self.start
        half = self.angle * progress * 0.5
        travel = self.length * progress * (math.sin(half) / half if half else 1.0)
        return x + travel * math.cos(yaw + half), y + travel * math.sin(yaw + half), yaw + 2 * half

    def derivatives(self, progress: float) -> tuple[tuple[float, ...], tuple[float, ...]]:
        if self.control_points:
            geometry = bezier.geometry(self.control_points, progress, self.start[2], self.length < 0)
            return geometry[1], geometry[2]
        yaw = self.start[2] + self.angle * progress
        cosine, sine = math.cos(yaw), math.sin(yaw)
        return (
            (self.length * cosine, self.length * sine, self.angle),
            (-self.length * self.angle * sine, self.length * self.angle * cosine, 0.0),
        )

    def extrema(self) -> tuple[tuple[float, float, float], ...]:
        if self.control_points:
            # Convex hull bounds position; tangent directions bound continuous yaw.
            sign = 1 if self.length > 0 else -1
            angles = [math.atan2(sign * v[1], sign * v[0]) - self.start[2]
                      for v in bezier.derivative(self.control_points)]
            yaw_bounds = [self.start[2] + math.atan2(math.sin(a), math.cos(a)) for a in angles]
            return tuple((x, y, yaw) for x, y in self.control_points for yaw in (min(yaw_bounds), max(yaw_bounds)))
        # All x/y extrema of an arc occur at a multiple of pi/2 in heading.
        points = [self.position(0.0), self.position(1.0)]
        if self.length and self.angle:
            start = self.start[2] % (2 * math.pi)
            low, high = sorted((start, start + self.angle))
            first = math.ceil(low / (math.pi / 2))
            last = min(math.floor(high / (math.pi / 2)), first + 3)
            for index in range(first, last + 1):
                points.append(self.position((index * math.pi / 2 - start) / self.angle))
        return tuple(points)


@dataclass(frozen=True, slots=True)
class SE2TrajectoryRequest(TrajectoryRequest):
    segments: tuple[SE2Segment, ...] = ()

    def __post_init__(self) -> None:
        TrajectoryRequest.__post_init__(self)
        if tuple(limit.position_unit for limit in self.limits) != ("m", "m", "rad"):
            raise TrajectoryError("INVALID_INPUT", "SE2 requires ordered x/y/yaw limits in m/m/rad")
        if type(self.segments) is not tuple or len(self.segments) > 4096:
            raise TrajectoryError("INVALID_INPUT", "SE2 segments must be a bounded tuple")
        offset = 0
        for segment in self.segments:
            if type(segment) is not SE2Segment or offset + segment.sample_count >= len(self.waypoints):
                raise TrajectoryError("INVALID_INPUT", "SE2 segments do not cover the supplied samples")
            for index in range(segment.sample_count + 1):
                expected = segment.position(index / segment.sample_count)
                actual = self.waypoints[offset + index]
                if any(abs(a - b) > 1e-7 for a, b in zip(actual, expected, strict=True)):
                    raise TrajectoryError("INVALID_INPUT", "SE2 samples disagree with analytic geometry or yaw winding")
            for point in segment.extrema():
                for position, limit in zip(point, self.limits, strict=True):
                    if (limit.min_position is not None and position < limit.min_position) or (
                        limit.max_position is not None and position > limit.max_position
                    ):
                        raise TrajectoryError("POSITION_LIMIT", f"SE2 arc exceeds {limit.joint_id!r} position limits")
            offset += segment.sample_count
        if self.segments:
            if offset != len(self.waypoints) - 1:
                raise TrajectoryError("INVALID_INPUT", "SE2 segments leave an uncovered path tail")
        elif any(point != self.waypoints[0] for point in self.waypoints):
            raise TrajectoryError("INVALID_INPUT", "moving SE2 paths require analytic segments")


def _merge_segments(segments: tuple[SE2Segment, ...]) -> list[SE2Segment]:
    result: list[SE2Segment] = []
    for segment in segments:
        if result and not segment.control_points and not result[-1].control_points:
            previous = result[-1]
            moving = previous.length * segment.length > 0 and previous.curvature == segment.curvature
            rotating = previous.rotation * segment.rotation > 0
            if moving or rotating:
                left = abs(previous.length if moving else previous.rotation)
                right = abs(segment.length if moving else segment.rotation)
                intervals = max(previous.sample_count / left, segment.sample_count / right) * (left + right)
                if math.isfinite(intervals) and intervals <= 65536:
                    count = math.ceil(intervals)
                    result[-1] = SE2Segment(
                        previous.start,
                        previous.length + segment.length,
                        previous.curvature,
                        previous.rotation + segment.rotation,
                        count,
                    )
                    continue
        result.append(segment)
    return result


def _progress_limits(segment: SE2Segment, request: SE2TrajectoryRequest) -> JointLimits:
    length, angle = abs(segment.length), abs(segment.angle)
    first: tuple[float, ...] = (
        (abs(segment.length * math.cos(segment.start[2])), abs(segment.length * math.sin(segment.start[2])), 0.0)
        if not angle
        else (length, length, angle)
    )
    second: tuple[float, ...] = (length * angle, length * angle, 0.0)
    third: tuple[float, ...] = (second[0] * angle, second[1] * angle, 0.0)
    if segment.control_points:
        first, second, third = bezier.bounds(segment.control_points)
    for value in (*first, *second, *third):
        finite(value, "SE2 derivative bound")
    # qdot=q' sdot; qddot=q' sddot+q'' sdot²;
    # qjerk=q' sjerk+3 q'' sdot sddot+q''' sdot³.
    # Straight translations and in-place rotations retain exactly the same
    # geometry at any command sampling rate. Search-output point spacing must
    # not become an implicit speed limit (e.g. 0.025 m * 60 Hz = 1.5 m/s).
    # Curved translation retains the existing chord-resolution restriction.
    velocity = (
        1.0 / (segment.sample_count * request.sample_period_s)
        if segment.length and (segment.curvature or segment.control_points) else math.inf
    )
    acceleration = jerk = math.inf
    for d1, d2, d3, limit in zip(first, second, third, request.limits, strict=True):
        if d1:
            velocity = min(velocity, limit.max_velocity / d1)
            acceleration = min(acceleration, limit.max_acceleration / (2 * d1 if d2 else d1))
            jerk = min(jerk, limit.max_jerk / (3 * d1 if d2 or d3 else d1))
        if d2:
            velocity = min(velocity, math.sqrt(limit.max_acceleration / (2 * d2)))
        if d3:
            velocity = min(velocity, (limit.max_jerk / (3 * d3)) ** (1 / 3))
    finite(velocity, "SE2 scalar velocity", positive=True)
    for d2, limit in zip(second, request.limits, strict=True):
        if d2:
            acceleration = min(acceleration, limit.max_jerk / (9 * d2 * velocity))
    return JointLimits("progress", "m", velocity, acceleration, jerk)


def _continuous(left: SE2Segment, right: SE2Segment) -> bool:
    """Require C2 pose geometry, including heading, in signed travel coordinates."""
    if left.length * right.length <= 0:
        return False
    if any(abs(a - b) > 1e-7 for a, b in zip(left.position(1), right.position(0), strict=True)):
        return False
    for order, (a, b) in enumerate(zip(left.derivatives(1), right.derivatives(0), strict=True), 1):
        for x, y in zip(a, b, strict=True):
            x, y = x / abs(left.length)**order, y / abs(right.length)**order
            if abs(x - y) > 1e-6 * max(1.0, abs(x), abs(y)):
                return False
    return True


def _time_run(group: list[SE2Segment], request: SE2TrajectoryRequest, minimum: float,
              max_duration: float, max_samples: int) -> TimedTrajectory:
    try:
        backend = importlib.import_module("ruckig")
    except ImportError as error:
        raise TrajectoryError("BACKEND_UNAVAILABLE", "install fastsim-plugin-mission[navigation]") from error
    spans = [abs(segment.length or segment.rotation) for segment in group]
    limits = [_progress_limits(segment, request) for segment in group]
    # A playback frame may straddle a join. Bound swept displacement on BOTH
    # sides, including its straight portion, by one admitted sampling step.
    swept_rate = min((length / (segment.sample_count * request.sample_period_s)
                      for segment, length in zip(group, spans, strict=True)
                      if segment.curvature or segment.control_points), default=math.inf)
    limits = [replace(limit, max_velocity=min(limit.max_velocity, swept_rate / length))
              for limit, length in zip(limits, spans, strict=True)]
    # Conservative endpoint speeds leave distance for jerk-limited acceleration
    # and braking in BOTH neighboring segments. Interior straight runs can still
    # accelerate to their own limit rather than inheriting the slowest blend.
    caps = [min(limit.max_velocity * length,
                math.sqrt(limit.max_acceleration * length**2 / 4),
                (limit.max_jerk * length**3 / 16)**(1 / 3))
            for limit, length in zip(limits, spans, strict=True)]
    junctions = [0.0, *(min(a, b) for a, b in pairwise(caps)), 0.0]
    profiles = []
    boundaries = [0.0]
    for index, (length, limit) in enumerate(zip(spans, limits, strict=True)):
        inp = backend.InputParameter(1)
        inp.current_position, inp.target_position = [0.0], [length]
        inp.current_velocity, inp.target_velocity = [junctions[index]], [junctions[index + 1]]
        inp.current_acceleration = inp.target_acceleration = [0.0]
        inp.max_velocity = [limit.max_velocity * length]
        inp.max_acceleration = [limit.max_acceleration * length]
        inp.max_jerk = [limit.max_jerk * length]
        profile = backend.Trajectory(1)
        try:
            status = backend.Ruckig(1).calculate(inp, profile)
        except backend.RuckigError as error:
            raise TrajectoryError("BACKEND_FAILED", str(error)) from error
        if status not in (backend.Result.Working, backend.Result.Finished):
            raise TrajectoryError("BACKEND_FAILED", f"Ruckig result: {status}")
        if not math.isfinite(profile.duration) or profile.duration <= 0:
            raise TrajectoryError("BACKEND_FAILED", "invalid SE2 time law duration")
        profiles.append(profile)
        boundaries.append(boundaries[-1] + profile.duration)
    raw_duration = boundaries[-1]
    duration = max(raw_duration, minimum)
    if not math.isfinite(duration) or duration > max_duration:
        raise TrajectoryError("BUDGET_EXCEEDED", "SE2 duration exceeds remaining execution budget")
    dt = request.sample_period_s
    ratio = duration / dt
    if not math.isfinite(ratio) or ratio > max_samples - 1:
        raise _SamplingBudgetExceeded("BUDGET_EXCEEDED", "SE2 sampling exceeds remaining execution budget")
    ticks = max(1, math.ceil(ratio))
    if ticks * dt > max_duration:
        raise TrajectoryError("BUDGET_EXCEEDED", "SE2 duration exceeds remaining execution budget")
    if ticks + 1 > max_samples:
        raise _SamplingBudgetExceeded("BUDGET_EXCEEDED", "SE2 sampling exceeds remaining execution budget")
    # One time scale for the ENTIRE run preserves moving junction velocities.
    scale = raw_duration / (ticks * dt)
    positions = [group[0].start]
    velocities = [(0.0, 0.0, 0.0)]
    accelerations = list(velocities)
    for tick in range(1, ticks):
        time = tick * dt * scale
        index = min(len(group) - 1, bisect_right(boundaries, time) - 1)
        p, v, a = profiles[index].at_time(time - boundaries[index])
        length = spans[index]
        progress = p[0] / length
        if (not all(math.isfinite(value) for value in (progress, v[0], a[0]))
                or not -1e-10 <= progress <= 1 + 1e-10 or v[0] < -1e-10):
            raise TrajectoryError("BACKEND_FAILED", "SE2 time law leaves its admitted segment")
        segment = group[index]
        progress = min(1.0, max(0.0, progress))
        velocity, acceleration = v[0] * scale / length, a[0] * scale**2 / length
        d1, d2 = segment.derivatives(progress)
        positions.append(segment.position(progress))
        velocities.append(tuple(value * velocity for value in d1))
        accelerations.append(tuple(first * acceleration + second * velocity**2
                                   for first, second in zip(d1, d2, strict=True)))
    positions.append(group[-1].position(1))
    velocities.append((0.0, 0.0, 0.0))
    accelerations.append((0.0, 0.0, 0.0))
    return TimedTrajectory(tuple(limit.joint_id for limit in request.limits),
                           tuple(limit.position_unit for limit in request.limits),
                           tuple(i * dt for i in range(ticks + 1)), tuple(positions),
                           tuple(velocities), tuple(accelerations), (0, ticks), "ruckig-scalar-se2/2")


def parameterize_se2(request: SE2TrajectoryRequest) -> TimedTrajectory:
    """Preserve admitted geometry; share moving boundary states only across C2 joins."""
    if type(request) is not SE2TrajectoryRequest:
        raise TrajectoryError("INVALID_INPUT", "request must be SE2TrajectoryRequest")
    if not request.segments:
        stationary = TrajectoryRequest(request.waypoints, request.limits, request.sample_period_s,
                                       request.max_duration_s, request.minimum_duration_s, request.max_samples)
        return replace(parameterize_polyline(stationary), backend="ruckig-scalar-se2/2")
    segments = _merge_segments(request.segments)
    groups: list[list[SE2Segment]] = []
    for segment in segments:
        if groups and _continuous(groups[-1][-1], segment):
            groups[-1].append(segment)
        else:
            groups.append([segment])

    def generate(minimums: list[float]) -> list[TimedTrajectory]:
        tracks = []
        duration, samples = 0.0, 1
        for group, minimum in zip(groups, minimums, strict=True):
            if duration >= request.max_duration_s:
                raise TrajectoryError("BUDGET_EXCEEDED", "SE2 trajectory exceeds remaining execution budget")
            if samples >= request.max_samples:
                raise _SamplingBudgetExceeded("BUDGET_EXCEEDED", "SE2 sampling exceeds remaining execution budget")
            track = _time_run(group, request, minimum, request.max_duration_s - duration,
                              request.max_samples - samples + 1)
            tracks.append(track)
            duration += track.duration_s
            samples += len(track.times_s) - 1
        return tracks

    tracks = generate([0.0] * len(groups))
    duration = sum(track.duration_s for track in tracks)
    if duration < request.minimum_duration_s:
        tracks = generate([track.duration_s / duration * request.minimum_duration_s for track in tracks])
    positions: list[tuple[float, ...]] = [segments[0].start]
    velocities: list[tuple[float, ...]] = [(0.0, 0.0, 0.0)]
    accelerations = list(velocities)
    stops = [0]
    for track in tracks:
        positions.extend(track.positions[1:])
        velocities.extend(track.velocities[1:])
        accelerations.extend(track.accelerations[1:])
        stops.append(len(positions) - 1)
    return TimedTrajectory(tuple(limit.joint_id for limit in request.limits),
                           tuple(limit.position_unit for limit in request.limits),
                           tuple(index * request.sample_period_s for index in range(len(positions))),
                           tuple(positions), tuple(velocities), tuple(accelerations), tuple(stops),
                           "ruckig-scalar-se2/2")
