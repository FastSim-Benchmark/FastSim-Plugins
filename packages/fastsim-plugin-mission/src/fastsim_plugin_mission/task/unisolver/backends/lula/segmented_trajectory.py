"""Native Lula timing with stationary joins at active position bounds."""
from __future__ import annotations

import bisect
import math
from itertools import pairwise
from typing import Any


class SegmentedLulaTrajectory:
    """Concatenate native segments, slowing each to an integer command interval.

    Native positions are never clipped or replaced by another interpolator.
    Integer intervals preserve every stationary join in the sampled trajectory.
    """

    start_time = 0.0

    def __init__(self, segments: list[Any], period: float) -> None:
        self.segments = tuple(segments)
        self.period = period
        self.intervals = tuple(
            max(1, math.ceil((float(s.end_time) - float(s.start_time)) / period))
            for s in segments
        )
        self.sample_intervals = sum(self.intervals)
        self.end_time = self.sample_intervals * period
        total = 0
        boundaries = []
        for count in self.intervals:
            total += count
            boundaries.append(total * period)
        self.boundaries = tuple(boundaries)

    def get_joint_targets(self, time: float) -> Any:
        if time < self.start_time or time > self.end_time:
            return None
        index = min(bisect.bisect_right(self.boundaries, time), len(self.segments) - 1)
        segment = self.segments[index]
        begin = 0.0 if index == 0 else self.boundaries[index - 1]
        scheduled_span = self.intervals[index] * self.period
        native_span = float(segment.end_time) - float(segment.start_time)
        scale = native_span / scheduled_span
        native_time = min(float(segment.end_time), max(float(segment.start_time),
                          float(segment.start_time) + (time - begin) * scale))
        sample = segment.get_joint_targets(native_time)
        if sample is None:
            return None
        position, velocity = sample
        return position, velocity * scale


def time_captured_waypoints(
    generator: Any, waypoints: Any, joint_names: tuple[str, ...],
    bounds: dict[str, tuple[float, float]], period: float, np: Any,
) -> Any:
    """Time native sections with stationary joins at existing waypoints.

    Stop at moving bound-touching waypoints to avoid plateau overshoot. Native
    interpolation may still overshoot before arriving at a bound; bisect only
    failed sections at an existing waypoint. A failed two-point section or a
    nonstationary join remains a failure. For N distinct consecutive waypoints,
    at most 2N-3 native calls are made, without changing positions or limits.
    """
    values = np.asarray(waypoints, dtype=float)
    # Consecutive identical positions add no geometric path or required dwell.
    if len(values) > 1:
        values = values[np.r_[True, np.any(values[1:] != values[:-1], axis=1)]]
    if len(values) < 3:
        return generator.compute_c_space_trajectory(values)
    moving = np.ptp(values, axis=0) > 1.0e-12
    split = []
    for index in range(1, len(values) - 1):
        touches = False
        for coordinate, name in enumerate(joint_names):
            if not moving[coordinate]:
                continue
            for bound in bounds[name]:
                if math.isfinite(bound) and abs(float(values[index, coordinate]) - bound) <= 1.0e-12:
                    touches = True
        if touches:
            split.append(index)
    segments = []
    boundaries = [0, *split, len(values) - 1]
    pending = list(pairwise(boundaries))[::-1]
    while pending:
        first, last = pending.pop()
        segment = generator.compute_c_space_trajectory(values[first:last + 1])
        if segment is None:
            if last - first < 2:
                return None
            # Push the right side first so accepted sections remain in path order.
            middle = (first + last) // 2
            pending.extend(((middle, last), (first, middle)))
            continue
        if not split and first == 0 and last == len(values) - 1:
            return segment
        span = float(segment.end_time) - float(segment.start_time)
        if not math.isfinite(span) or span <= 0:
            return None
        for time, expected in ((segment.start_time, values[first]), (segment.end_time, values[last])):
            sample = segment.get_joint_targets(time)
            if sample is None:
                return None
            position, velocity = sample
            acceleration = segment.get_joint_accelerations(time)
            arrays = tuple(np.asarray(v, dtype=float).reshape(-1) for v in (position, velocity, acceleration))
            if any(v.shape != expected.shape or not np.all(np.isfinite(v)) for v in arrays):
                return None
            if (np.max(np.abs(arrays[0] - expected)) > 1.0e-8
                    or np.max(np.abs(arrays[1])) > 1.0e-8 or np.max(np.abs(arrays[2])) > 1.0e-8):
                return None
        segments.append(segment)
    return SegmentedLulaTrajectory(segments, period)
