"""Time laws for analytic SE(2) primitives, including curvature derivatives."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from .model import JointLimits, TimedTrajectory, TrajectoryError, TrajectoryRequest, finite
from .ruckig import parameterize_polyline


@dataclass(frozen=True, slots=True)
class SE2Segment:
    start: tuple[float, float, float]
    length: float
    curvature: float
    rotation: float
    sample_count: int

    def __post_init__(self) -> None:
        if type(self.start) is not tuple or len(self.start) != 3:
            raise TrajectoryError("INVALID_INPUT", "SE2 segment start must have three axes")
        for value in (*self.start, self.length, self.curvature, self.rotation):
            finite(value, "SE2 geometry")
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
        x, y, yaw = self.start
        half = self.angle * progress * 0.5
        travel = self.length * progress * (math.sin(half) / half if half else 1.0)
        return x + travel * math.cos(yaw + half), y + travel * math.sin(yaw + half), yaw + 2 * half

    def derivatives(self, progress: float) -> tuple[tuple[float, ...], tuple[float, ...]]:
        yaw = self.start[2] + self.angle * progress
        cosine, sine = math.cos(yaw), math.sin(yaw)
        return (
            (self.length * cosine, self.length * sine, self.angle),
            (-self.length * self.angle * sine, self.length * self.angle * cosine, 0.0),
        )

    def extrema(self) -> tuple[tuple[float, float, float], ...]:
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
        if result:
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
    first = (
        (abs(segment.length * math.cos(segment.start[2])), abs(segment.length * math.sin(segment.start[2])), 0.0)
        if not angle
        else (length, length, angle)
    )
    second = (length * angle, length * angle, 0.0)
    third = (second[0] * angle, second[1] * angle, 0.0)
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
        if segment.length and segment.curvature else math.inf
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


def parameterize_se2(request: SE2TrajectoryRequest) -> TimedTrajectory:
    """Retain analytic arcs and stop only at primitive derivative discontinuities."""
    if type(request) is not SE2TrajectoryRequest:
        raise TrajectoryError("INVALID_INPUT", "request must be SE2TrajectoryRequest")
    if not request.segments:
        stationary = TrajectoryRequest(
            request.waypoints,
            request.limits,
            request.sample_period_s,
            request.max_duration_s,
            request.minimum_duration_s,
            request.max_samples,
        )
        return replace(parameterize_polyline(stationary), backend="ruckig-scalar-se2/1")
    segments = _merge_segments(request.segments)

    def generate(minimums: list[float]) -> list[TimedTrajectory]:
        tracks = []
        duration, samples = 0.0, 1
        for segment, minimum in zip(segments, minimums, strict=True):
            if (
                samples >= request.max_samples
                or duration >= request.max_duration_s
                or minimum > request.max_duration_s - duration
            ):
                raise TrajectoryError("BUDGET_EXCEEDED", "SE2 trajectory exceeds remaining execution budget")
            track = parameterize_polyline(
                TrajectoryRequest(
                    ((0.0,), (1.0,)),
                    (_progress_limits(segment, request),),
                    request.sample_period_s,
                    request.max_duration_s - duration,
                    minimum,
                    request.max_samples - samples + 1,
                )
            )
            tracks.append(track)
            duration += track.duration_s
            samples += len(track.times_s) - 1
        return tracks

    tracks = generate([0.0] * len(segments))
    duration = sum(track.duration_s for track in tracks)
    if duration < request.minimum_duration_s:
        tracks = generate([track.duration_s / duration * request.minimum_duration_s for track in tracks])
    positions: list[tuple[float, ...]] = [segments[0].start]
    velocities: list[tuple[float, ...]] = [(0.0, 0.0, 0.0)]
    accelerations = list(velocities)
    stops = [0]
    for segment, track in zip(segments, tracks, strict=True):
        for p, v, a in zip(track.positions[1:], track.velocities[1:], track.accelerations[1:], strict=True):
            d1, d2 = segment.derivatives(p[0])
            positions.append(segment.position(p[0]))
            velocities.append(tuple(derivative * v[0] for derivative in d1))
            accelerations.append(tuple(first * a[0] + second * v[0] ** 2 for first, second in zip(d1, d2, strict=True)))
        stops.append(len(positions) - 1)
    return TimedTrajectory(
        tuple(limit.joint_id for limit in request.limits),
        tuple(limit.position_unit for limit in request.limits),
        tuple(index * request.sample_period_s for index in range(len(positions))),
        tuple(positions),
        tuple(velocities),
        tuple(accelerations),
        tuple(stops),
        "ruckig-scalar-se2/1",
    )
