"""Pure, bounded actuator proposals; samples are never future observations."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from typing import Any


@dataclass(frozen=True, slots=True)
class _ReferenceWindowConfiguration:
    frame_period_s: float
    duration_s: float
    intervals: int

    @classmethod
    def create(cls, frame_period_s: float, maximum_s: float, controller_dt: float) -> _ReferenceWindowConfiguration:
        values = (frame_period_s, maximum_s, controller_dt)
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(value) or value <= 0. for value in values):
            raise ValueError("reference window requires positive finite physical timing")
        if maximum_s > min(.1, controller_dt):
            raise ValueError("reference window exceeds the controller's fresh horizon")
        if frame_period_s > maximum_s:
            raise ValueError("reference window contains no legal physical interval")
        period, maximum = float(frame_period_s), float(maximum_s)
        exact_period, exact_maximum = Fraction.from_float(period), Fraction.from_float(maximum)
        intervals = min(15, exact_maximum//exact_period)
        # The Host has already selected an exact rational physics-tick grid.
        # Its two independently rounded float conversions need not multiply
        # back exactly (e.g. 7 * float(1/70) < float(1/10)). Only overlapping
        # round-to-nearest cells can denote that same admitted endpoint; this
        # is not an arbitrary timing epsilon or an enlarged horizon.
        def rounding_cell(value: float) -> tuple[Fraction, Fraction]:
            exact = Fraction.from_float(value)
            return ((exact+Fraction.from_float(math.nextafter(value, -math.inf)))/2,
                    (exact+Fraction.from_float(math.nextafter(value, math.inf)))/2)

        period_low, period_high = rounding_cell(period)
        maximum_low, maximum_high = rounding_cell(maximum)
        for count in (min(15, intervals+1), intervals):
            if (count >= 1 and count*period_low <= maximum_high
                    and count*period_high >= maximum_low):
                return cls(period, maximum, count)
        if intervals < 1:
            raise ValueError("reference window contains no legal physical interval")
        duration = float(intervals*exact_period)
        return cls(period, duration, intervals)


def _interpolate_reference_window(robot: Any, previous_q: Any, candidate_q: Any,
                                  configuration: _ReferenceWindowConfiguration) -> tuple[tuple[float, Any], ...]:
    """Keep the original manifold branch and include the exact two endpoints."""
    import numpy as np
    import pinocchio as pin

    previous = robot.validate_configuration(previous_q).copy()
    candidate = robot.validate_configuration(candidate_q).copy()
    delta = pin.difference(robot.model, previous, candidate)
    if not np.isfinite(delta).all():
        raise ValueError("reference window has a nonfinite tangent")
    samples: list[tuple[float, Any]] = []
    for index in range(configuration.intervals+1):
        fraction = index/configuration.intervals
        q = previous.copy() if index == 0 else (
            candidate.copy() if index == configuration.intervals
            else pin.integrate(robot.model, previous, delta*fraction)
        )
        observed = pin.difference(robot.model, previous, q)
        if not np.allclose(observed, delta*fraction, rtol=0., atol=32*np.finfo(float).eps):
            raise ValueError("reference window changes its manifold tangent")
        q.setflags(write=False)
        time_s = (configuration.duration_s if index == configuration.intervals
                  else fraction*configuration.duration_s)
        samples.append((time_s, q))
    return tuple(samples)
