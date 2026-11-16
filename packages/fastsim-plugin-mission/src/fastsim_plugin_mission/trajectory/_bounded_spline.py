"""Private quintic joint reference with convex-hull position/derivative bounds.

This changes the supplied joint polyline. Cartesian callers must recertify
the new curve. No new geometric or collision guarantee follows from timing.
"""

from __future__ import annotations

import math
from typing import Any

from .model import TrajectoryError


class BoundedSplineReference:
    """C4 inside the path and stationary C2 endpoints on one uniform clock."""

    def __init__(
        self, points: Any, lower: Any, upper: Any, velocity: Any, acceleration: Any,
        jerk: Any, period: float, minimum_duration: float, max_samples: int, np: Any,
    ) -> None:
        self._np = np
        values = np.asarray(points, dtype=float)
        limits = tuple(np.asarray(v, dtype=float) for v in (velocity, acceleration, jerk))
        if (values.ndim != 2 or not len(values) or not values.shape[1]
                or not np.all(np.isfinite(values))
                or any(v.shape != (values.shape[1],) or not np.all(np.isfinite(v)) or np.any(v <= 0)
                       for v in limits)
                or not math.isfinite(period) or period <= 0
                or not math.isfinite(minimum_duration) or minimum_duration < 0
                or type(max_samples) is not int or max_samples < 2):
            raise TrajectoryError("INVALID_INPUT", "bounded spline requires finite points, positive V/A/J and a clock")
        lower, upper = np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)
        if (lower.shape != (values.shape[1],) or upper.shape != lower.shape
                or np.any(np.isnan(lower)) or np.any(np.isnan(upper)) or np.any(lower > upper)):
            raise TrajectoryError("INVALID_INPUT", "bounded spline position intervals do not match coordinates")
        if np.any(values < lower) or np.any(values > upper):
            raise TrajectoryError("POSITION_LIMIT", "bounded spline input exceeds position limits")
        if len(values) > 1:
            values = values[np.r_[True, np.any(values[1:] != values[:-1], axis=1)]]
        self.first, self.last = values[0].copy(), values[-1].copy()
        # Three identical endpoint controls impose zero first and second
        # derivatives. Open clamping keeps the measured endpoints exact.
        controls = np.vstack((np.repeat(values[:1], 3, axis=0), values[1:-1],
                              np.repeat(values[-1:], 3, axis=0)))
        interior = len(controls) - 6
        knots = np.r_[np.zeros(6), np.arange(1, interior + 1) / (interior + 1), np.ones(6)]
        self._levels = [(controls, knots, 5)]
        duration = max(period, minimum_duration)
        for order, limit in enumerate(limits, 1):
            controls, knots, degree = self._levels[-1]
            denominator = knots[degree + 1:degree + len(controls)] - knots[1:len(controls)]
            if np.any(denominator <= 0):
                raise TrajectoryError("INVALID_INPUT", "bounded spline has a singular derivative domain")
            controls = degree * np.diff(controls, axis=0) / denominator[:, None]
            if not np.all(np.isfinite(controls)):
                raise TrajectoryError("INVALID_INPUT", "bounded spline derivative is not representable")
            self._levels.append((controls, knots[1:-1], degree - 1))
            # A derivative B-spline stays inside its derivative-control hull.
            # Outward rounding reserves arithmetic error before time dilation.
            bound = np.nextafter(np.max(np.abs(controls), axis=0), np.inf) * (1 + 128 * math.ulp(1.0))
            required = float(np.max((bound / limit) ** (1 / order)))
            duration = max(duration, required)
        if not math.isfinite(duration) or duration / period > max_samples - 1:
            raise TrajectoryError("BUDGET_EXCEEDED", "bounded spline exceeds its time/sample budget")
        self.sample_intervals = max(1, math.ceil(duration / period))
        self.period_s = period
        self.duration_s = self.sample_intervals * period
        if self.duration_s < duration:
            self.sample_intervals += 1
            self.duration_s = self.sample_intervals * period
        if self.sample_intervals >= max_samples:
            raise TrajectoryError("BUDGET_EXCEEDED", "bounded spline alignment exceeds its sample budget")
        self.knots_s = tuple(float(value * self.duration_s) for value in np.unique(self._levels[0][1]))
        self.lower, self.upper = lower, upper

    def _evaluate(self, progress: float, order: int) -> Any:
        controls, knots, degree = self._levels[order]
        if progress == 0:
            return controls[0].copy()
        if progress == 1:
            return controls[-1].copy()
        span = min(len(controls) - 1, max(degree, int(self._np.searchsorted(knots, progress, side="right")) - 1))
        work = controls[span - degree:span + 1].copy()
        for level in range(1, degree + 1):
            for index in range(degree, level - 1, -1):
                first = span - degree + index
                alpha = (progress - knots[first]) / (knots[first + degree - level + 1] - knots[first])
                work[index] = work[index - 1] + alpha * (work[index] - work[index - 1])
        return work[degree]

    def at(self, time_s: float) -> tuple[Any, Any, Any]:
        if not math.isfinite(time_s) or not 0 <= time_s <= self.duration_s:
            raise TrajectoryError("INVALID_INPUT", "bounded spline sample is outside its domain")
        progress = time_s / self.duration_s
        position = self._evaluate(progress, 0)
        if self._np.any(position < self.lower) or self._np.any(position > self.upper):
            raise TrajectoryError("POSITION_LIMIT", "bounded spline evaluation exceeds position limits")
        return (position, self._evaluate(progress, 1) / self.duration_s,
                self._evaluate(progress, 2) / self.duration_s**2)

    def jerk_at(self, time_s: float) -> Any:
        if not math.isfinite(time_s) or not 0 <= time_s <= self.duration_s:
            raise TrajectoryError("INVALID_INPUT", "bounded spline jerk sample is outside its domain")
        return self._evaluate(time_s / self.duration_s, 3) / self.duration_s**3
