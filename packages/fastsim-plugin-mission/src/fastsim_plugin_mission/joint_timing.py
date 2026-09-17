"""Time physical joint paths against captured, effective SI velocity limits."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

from fastsim.api.scene import SceneCatalogSnapshot
from fastsim.plugins import PluginContractError


@dataclass(frozen=True, slots=True)
class JointPathTiming:
    interval_s: float
    missing_velocity_limits: tuple[str, ...]


def physical_joint_path_timing(
    catalog: SceneCatalogSnapshot, *, entity_id: str, axes: tuple[str, ...],
    position_units: tuple[str, ...], path: tuple[tuple[float, ...], ...], requested_interval_s: float,
) -> JointPathTiming:
    """Stretch each linear segment uniformly; never infer a missing physical limit.

    Missing limits preserve the explicitly authored duration and are returned for
    the caller's diagnostic event. Held coordinates do not require a speed limit.
    """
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
    return JointPathTiming(interval, tuple(missing))
