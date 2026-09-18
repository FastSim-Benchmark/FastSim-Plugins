"""Time physical joint paths against captured, effective SI velocity limits."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from itertools import pairwise

from fastsim.api.scene import SceneCatalogSnapshot
from fastsim.plugins import PluginContractError


@dataclass(frozen=True, slots=True)
class JointPathTiming:
    interval_s: float
    missing_velocity_limits: tuple[str, ...]
    velocity_limited_interval_s: float
    scheduled_duration_s: float


def physical_joint_path_timing(
    catalog: SceneCatalogSnapshot, *, entity_id: str, axes: tuple[str, ...],
    position_units: tuple[str, ...], path: tuple[tuple[float, ...], ...], requested_interval_s: float,
    physics_hz: float | None, rate_policy: str | None, max_command_rate_hz: float, timeout_s: float,
) -> JointPathTiming:
    """Stretch each linear segment uniformly; never infer a missing physical limit.

    Missing limits preserve the authored lower bound and are returned for the
    caller's diagnostic event. Clock and target-rate constraints still apply.
    Held coordinates do not require a speed limit.
    """
    if physics_hz is None or rate_policy is None:
        raise PluginContractError("physical joint timing requires frozen run.info clock metadata (Core >=0.1.0a44)")
    if rate_policy not in {"exact", "accumulate"}:
        raise PluginContractError("physical joint timing requires exact or accumulate rate_policy")
    for name, value in (("physics_hz", physics_hz), ("max_command_rate_hz", max_command_rate_hz),
                        ("timeout_s", timeout_s)):
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise PluginContractError(f"physical joint timing {name} must be finite and positive")
    if not math.isfinite(requested_interval_s) or requested_interval_s <= 0:
        raise PluginContractError("physical joint interval must be finite and positive")
    if len(path) < 2 or not axes or len(set(axes)) != len(axes) or len(axes) != len(position_units):
        raise PluginContractError("physical joint timing requires distinct axes and at least two waypoints")
    if any(len(row) != len(axes) or any(not math.isfinite(value) for value in row) for row in path):
        raise PluginContractError("physical joint timing requires finite, exactly aligned path coordinates")
    articulations = [item for item in catalog.articulations if item.entity_id == entity_id]
    if len(articulations) != 1:
        raise PluginContractError("physical joint timing requires the exact captured articulation")
    interval = requested_interval_s
    missing = []
    for column, (axis, unit) in enumerate(zip(axes, position_units, strict=True)):
        matches = [joint for joint in articulations[0].joints if joint.authored_name == axis]
        if len(matches) != 1 or matches[0].position_unit != unit:
            raise PluginContractError("physical joint timing axes do not uniquely match captured names and SI units")
        delta = max(abs(right[column] - left[column]) for left, right in pairwise(path))
        if delta == 0.0:
            continue
        limit = matches[0].max_velocity
        if limit is None:
            missing.append(axis)
        elif not math.isfinite(limit) or limit <= 0:
            raise PluginContractError("captured effective joint velocity limits must be finite and positive")
        else:
            interval = max(interval, delta / limit)
    velocity_interval = interval
    # Recover the compact rational tick duration at the public float boundary.
    period = 1.0 / physics_hz
    command_period = 1.0 / max_command_rate_hz
    if not math.isfinite(period) or not math.isfinite(command_period):
        raise PluginContractError("physical joint timing exceeds the representable clock range")
    tick = Fraction(str(period)).limit_denominator(10**12)
    if tick <= 0 or not math.isfinite(interval):
        raise PluginContractError("physical joint timing exceeds the representable clock range")
    interval = max(interval, float(tick), command_period)
    if rate_policy == "exact":
        ticks = math.ceil(Fraction(str(interval)).limit_denominator(10**12) / tick)
        aligned = float(ticks * tick)
        # Never shorten a lower bound, including a value just above a tick edge.
        if aligned < interval:
            ticks += 1
        interval = float(ticks * tick)
    duration = interval * (len(path) - 1)
    if not math.isfinite(duration):
        raise PluginContractError("physical joint timing duration must be finite")
    scheduled_duration = float(math.ceil(Fraction(str(duration)).limit_denominator(10**12) / tick) * tick)
    if scheduled_duration >= timeout_s:
        raise PluginContractError("physical joint timing duration leaves no completion budget within motion_timeout_s")
    return JointPathTiming(interval, tuple(missing), velocity_interval, scheduled_duration)
