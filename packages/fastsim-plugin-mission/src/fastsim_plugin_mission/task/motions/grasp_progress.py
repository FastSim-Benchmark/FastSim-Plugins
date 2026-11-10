"""Bound single-grasp progress when non-tangential tracking deteriorates."""

from __future__ import annotations

import math


def grasp_progress_scale(
    transverse_error_m: float,
    inclination_error_rad: float,
    position_tolerance_m: float,
    inclination_tolerance_rad: float,
    *,
    tangential_error_m: float = 0.,
) -> float:
    """Reduce arc advance outside alignment precision, preserving its anchor.

    Tangential deflection has one full position-precision allowance for pulling
    preload; transverse drift and tilt have half precision. This scale only budgets
    forward progress; it neither changes contact acceptance nor certifies a
    force-closed grasp.
    """
    values = (transverse_error_m, inclination_error_rad, position_tolerance_m,
              inclination_tolerance_rad, tangential_error_m)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Grasp progress requires finite alignment measurements")
    if (min(transverse_error_m, inclination_error_rad, tangential_error_m) < 0
            or min(position_tolerance_m, inclination_tolerance_rad) <= 0):
        raise ValueError("Grasp progress requires nonnegative errors and positive tolerances")
    # Reserve half of the alignment precision before reducing forward load;
    # waiting until the full precision is consumed reacts too late to slip.
    severity = max(1., 2 * transverse_error_m / position_tolerance_m,
                   2 * inclination_error_rad / inclination_tolerance_rad,
                   tangential_error_m / position_tolerance_m)
    return (1. / severity) ** 2
