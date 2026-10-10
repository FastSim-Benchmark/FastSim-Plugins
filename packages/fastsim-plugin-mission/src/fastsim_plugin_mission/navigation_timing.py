"""Fit analytic navigation references and endpoint holds into control budgets."""

from __future__ import annotations

import math
from dataclasses import replace

from .trajectory import SE2TrajectoryRequest, TimedTrajectory, TrajectoryError, parameterize_se2
from .trajectory.model import finite
from .trajectory.se2 import _SamplingBudgetExceeded


def parameterize_navigation(request: SE2TrajectoryRequest, hold_duration_s: float) -> TimedTrajectory:
    """Retiming preserves geometry and limits; only frame exhaustion permits retry."""
    finite(hold_duration_s, "navigation endpoint hold")
    if hold_duration_s < 0:
        raise TrajectoryError("INVALID_INPUT", "navigation endpoint hold must be nonnegative")
    # Integer divisors of the command rate retain the admitted physics tick grid.
    # Bound retries independently of path size; never decimate a timed trajectory.
    for multiplier in (1, 2, 4, 8, 16, 32, 64):
        period = request.sample_period_s * multiplier
        hold_count = max(1, math.ceil(hold_duration_s / period))
        duration_budget = request.max_duration_s - hold_count * period
        if duration_budget <= 0 or duration_budget < request.minimum_duration_s:
            raise TrajectoryError("BUDGET_EXCEEDED", "navigation endpoint hold exceeds duration budget")
        if request.max_samples - hold_count < 2:
            error = _SamplingBudgetExceeded("BUDGET_EXCEEDED", "navigation hold exhausts frame budget")
            continue
        candidate = replace(request, sample_period_s=period, max_duration_s=duration_budget,
                            max_samples=request.max_samples - hold_count)
        try:
            trajectory = parameterize_se2(candidate)
        except _SamplingBudgetExceeded as failure:
            error = failure
            continue
        zero = tuple(0.0 for _ in trajectory.joint_ids)
        count = len(trajectory.times_s)
        return replace(
            trajectory,
            times_s=(*trajectory.times_s, *((count - 1 + i) * period for i in range(1, hold_count + 1))),
            positions=(*trajectory.positions, *((trajectory.positions[-1],) * hold_count)),
            velocities=(*trajectory.velocities, *((zero,) * hold_count)),
            accelerations=(*trajectory.accelerations, *((zero,) * hold_count)),
            stop_indices=(*trajectory.stop_indices, count + hold_count - 1),
        )
    raise error
