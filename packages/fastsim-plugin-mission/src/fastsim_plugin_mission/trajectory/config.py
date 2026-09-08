"""Strict Mission configuration binding for reusable trajectory constraints."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType

from .model import JointLimits, TrajectoryError, finite


@dataclass(frozen=True, slots=True)
class NavigationTrajectoryProfile:
    joints: Mapping[str, JointLimits]
    stationary_velocity_tolerances: Mapping[str, float]
    max_samples: int

    def ordered_limits(self, joint_ids: tuple[str, ...], units: tuple[str, ...]) -> tuple[JointLimits, ...]:
        if set(joint_ids) != set(self.joints):
            raise TrajectoryError("INVALID_INPUT", "trajectory joint IDs must exactly match target axes")
        limits = tuple(self.joints[joint_id] for joint_id in joint_ids)
        if tuple(item.position_unit for item in limits) != units:
            raise TrajectoryError("INVALID_INPUT", "trajectory units differ from target units")
        return limits


def decode_trajectory_profiles(value: object) -> Mapping[str, NavigationTrajectoryProfile]:
    if value is None:
        return MappingProxyType({})
    if not isinstance(value, Mapping):
        raise TrajectoryError("INVALID_INPUT", "trajectory_limits must map solver profiles to constraints")
    profiles = {}
    fields = {
        "position_unit",
        "max_velocity",
        "max_acceleration",
        "max_jerk",
        "min_position",
        "max_position",
        "stationary_velocity_tolerance",
    }
    required = fields - {"min_position", "max_position"}
    for profile, raw in value.items():
        if type(profile) is not str or not profile or not isinstance(raw, Mapping):
            raise TrajectoryError("INVALID_INPUT", "trajectory profile must be a named mapping")
        if set(raw) - {"joints", "max_samples"} or "joints" not in raw:
            raise TrajectoryError("INVALID_INPUT", f"trajectory profile {profile!r} requires joints")
        joints = raw["joints"]
        if not isinstance(joints, Mapping) or not 1 <= len(joints) <= 128:
            raise TrajectoryError("INVALID_INPUT", "joints must be a nonempty mapping with at most 128 axes")
        limits = {}
        tolerances = {}
        for joint_id, config in joints.items():
            if type(joint_id) is not str or not isinstance(config, Mapping):
                raise TrajectoryError("INVALID_INPUT", "each trajectory joint requires a named mapping")
            if set(config) - fields or required - set(config):
                raise TrajectoryError("INVALID_INPUT", f"incomplete or unknown trajectory limits for {joint_id!r}")
            limits[joint_id] = JointLimits(
                joint_id=joint_id,
                position_unit=config["position_unit"],
                max_velocity=config["max_velocity"],
                max_acceleration=config["max_acceleration"],
                max_jerk=config["max_jerk"],
                min_position=config.get("min_position"),
                max_position=config.get("max_position"),
            )
            tolerance = finite(config["stationary_velocity_tolerance"], "stationary_velocity_tolerance")
            if not 0 <= tolerance <= limits[joint_id].max_velocity:
                raise TrajectoryError("INVALID_INPUT", "stationary velocity tolerance must be within [0, max_velocity]")
            tolerances[joint_id] = tolerance
        maximum = raw.get("max_samples", 4096)
        if type(maximum) is not int or not 2 <= maximum <= 4096:
            raise TrajectoryError("INVALID_INPUT", "Mission max_samples must be in [2, 4096]")
        profiles[profile] = NavigationTrajectoryProfile(MappingProxyType(limits), MappingProxyType(tolerances), maximum)
    return MappingProxyType(profiles)
