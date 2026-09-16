"""Bounded goal sets, resolved without solver or execution ownership."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass, field
from itertools import product
from types import MappingProxyType

from .planar import PlanarMapping, principal_yaw

MAX_GOALS = 256


def finite(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


@dataclass(frozen=True, slots=True)
class JointSample:
    minimum: float
    maximum: float
    count: int
    reference: str = "current"

    def __post_init__(self) -> None:
        finite(self.minimum, "sample minimum")
        finite(self.maximum, "sample maximum")
        if self.minimum > self.maximum or type(self.count) is not int or not 1 <= self.count <= MAX_GOALS:
            raise ValueError("sample requires ordered bounds and count in 1..256")
        if self.count == 1 and self.minimum != self.maximum:
            raise ValueError("one sample requires equal bounds")
        if self.reference not in {"current", "absolute"}:
            raise ValueError("sample reference must be current or absolute")

    def values(self, current: float) -> tuple[float, ...]:
        offset = finite(current, "sample current") if self.reference == "current" else 0.0
        return tuple(finite(offset + self.minimum + (self.maximum - self.minimum) * i / max(1, self.count - 1),
                            "sample value") for i in range(self.count))


@dataclass(frozen=True, slots=True)
class PlanarPose:
    """World base coordinates in metres and radians."""

    x: float
    y: float
    yaw: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "yaw"):
            object.__setattr__(self, name, finite(getattr(self, name), f"planar pose {name}"))

    @property
    def row(self) -> tuple[float, float, float]:
        return self.x, self.y, self.yaw


@dataclass(frozen=True, slots=True)
class PlanarRegion:
    """A world XY disk and a bounded heading interval around one nominal pose."""

    center: PlanarPose
    radius_m: float
    position_samples: int = 5
    yaw_tolerance_rad: float = 0.0
    yaw_samples: int = 1

    def __post_init__(self) -> None:
        if not isinstance(self.center, PlanarPose):
            raise TypeError("region center must be a planar pose")
        if finite(self.radius_m, "region radius_m") < 0:
            raise ValueError("region radius_m must be nonnegative")
        if not 0 <= finite(self.yaw_tolerance_rad, "region yaw_tolerance_rad") <= math.pi:
            raise ValueError("region heading tolerance must be in [0, pi]")
        for label, count, extent in (("position", self.position_samples, self.radius_m),
                                     ("yaw", self.yaw_samples, self.yaw_tolerance_rad)):
            if type(count) is not int or not 1 <= count <= 15 or count % 2 != 1:
                raise ValueError(f"region {label} samples must be odd and in 1..15")
            if (extent == 0) != (count == 1):
                raise ValueError(f"region {label} uses one sample exactly when its extent is zero")
        if len(self.poses()) > MAX_GOALS:
            raise ValueError("planar goal set exceeds 256 candidates")

    def poses(self) -> tuple[PlanarPose, ...]:
        xy = JointSample(-self.radius_m, self.radius_m, self.position_samples).values(0.0)
        yaw = JointSample(-self.yaw_tolerance_rad, self.yaw_tolerance_rad, self.yaw_samples).values(0.0)
        # Put the nominal candidate first without ranking any solved trajectories.
        offsets = [(x, y, angle) for x, y, angle in product(xy, xy, yaw)
                   if math.hypot(x, y) <= self.radius_m + 1e-12]
        offsets.sort(key=lambda row: (sum(v * v for v in row), row))
        return tuple(PlanarPose(self.center.x + x, self.center.y + y, principal_yaw(self.center.yaw + angle))
                     for x, y, angle in offsets)


@dataclass(frozen=True, slots=True)
class PlanarGoalSet:
    poses: tuple[PlanarPose, ...] = ()
    region: PlanarRegion | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.poses, tuple) or any(not isinstance(p, PlanarPose) for p in self.poses):
            raise TypeError("goalset poses must contain planar poses")
        if bool(self.poses) == (self.region is not None):
            raise ValueError("planar goalset requires exactly one of poses or region")
        if self.region is not None and not isinstance(self.region, PlanarRegion):
            raise TypeError("goalset region must be a planar region")
        if not 1 <= len(self.values()) <= MAX_GOALS:
            raise ValueError("planar goalset requires 1..256 candidates")

    def values(self) -> tuple[PlanarPose, ...]:
        return self.region.poses() if self.region is not None else self.poses


def _closed(value: object, allowed: set[str], label: str) -> dict[str, object]:
    if not isinstance(value, Mapping) or any(type(k) is not str for k in value):
        raise ValueError(f"{label} must be a mapping")
    if set(value) - allowed:
        raise ValueError(f"unknown {label} fields: {sorted(set(value) - allowed)}")
    return dict(value)


def decode_planar_pose(value: object) -> PlanarPose:
    raw = _closed(value, {"x", "y", "yaw"}, "planar pose")
    if set(raw) != {"x", "y", "yaw"}:
        raise ValueError("planar pose requires x, y and yaw")
    return PlanarPose(*(finite(raw[k], k) for k in ("x", "y", "yaw")))


def decode_planar_goalset(value: object) -> PlanarGoalSet:
    raw = _closed(value, {"poses", "region"}, "planar goalset")
    if set(raw) == {"poses"}:
        poses = raw["poses"]
        if not isinstance(poses, (list, tuple)) or not 1 <= len(poses) <= MAX_GOALS:
            raise ValueError("planar goalset requires 1..256 poses")
        return PlanarGoalSet(tuple(decode_planar_pose(p) for p in poses))
    if set(raw) != {"region"}:
        raise ValueError("planar goalset requires exactly one of poses or region")
    region = _closed(raw["region"], {"center", "radius_m", "position_samples", "yaw_tolerance_rad", "yaw_samples"},
                     "planar region")
    if not {"center", "radius_m"} <= set(region):
        raise ValueError("planar region requires center and radius_m")
    return PlanarGoalSet(region=PlanarRegion(
        center=decode_planar_pose(region["center"]), radius_m=finite(region["radius_m"], "radius_m"),
        position_samples=region.get("position_samples", 5),  # type: ignore[arg-type]
        yaw_tolerance_rad=finite(region.get("yaw_tolerance_rad", 0.0), "yaw_tolerance_rad"),
        yaw_samples=region.get("yaw_samples", 1),  # type: ignore[arg-type]
    ))


def encode_planar_goalset(value: PlanarGoalSet) -> dict[str, object]:
    return {"region": asdict(value.region)} if value.region is not None else {"poses": [asdict(p) for p in value.poses]}


def _joint_values(value: object) -> Mapping[str, float]:
    if not isinstance(value, Mapping) or any(type(k) is not str or not k or k != k.strip() for k in value):
        raise ValueError("joint candidate requires exact joint names")
    return MappingProxyType({name: finite(number, f"joint {name}") for name, number in value.items()})


@dataclass(frozen=True, slots=True)
class JointGoalSet:
    """Correlated partial goals, optional joint sampling and world base goals."""

    samples: Mapping[str, JointSample] = field(default_factory=dict)
    candidates: tuple[Mapping[str, float], ...] = ()
    base: PlanarGoalSet | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.samples, Mapping) or any(type(n) is not str or not n or n != n.strip()
                or not isinstance(s, JointSample) for n, s in self.samples.items()):
            raise ValueError("goalset samples require joint names and samples")
        if not isinstance(self.candidates, tuple):
            raise TypeError("joint goalset candidates must be a tuple")
        candidates = tuple(_joint_values(row) for row in self.candidates)
        keys = set(candidates[0]) if candidates else set()
        if candidates and (not keys or any(set(row) != keys for row in candidates)):
            raise ValueError("joint candidates require the same nonempty joint layout")
        if keys & set(self.samples):
            raise ValueError("candidate and sampled joints must be disjoint")
        if self.base is not None and not isinstance(self.base, PlanarGoalSet):
            raise TypeError("base goalset must be a planar goalset")
        count = max(1, len(candidates)) * math.prod(s.count for s in self.samples.values())
        count *= len(self.base.values()) if self.base is not None else 1
        if count > MAX_GOALS:
            raise ValueError("joint goalset exceeds 256 candidates")
        if not self.samples and not candidates and self.base is None:
            raise ValueError("joint goalset requires samples, candidates or base")
        object.__setattr__(self, "samples", MappingProxyType(dict(self.samples)))
        object.__setattr__(self, "candidates", candidates)

    def joint_names(self, base_joints: tuple[str, ...] = ()) -> set[str]:
        names = set(self.samples) | (set(self.candidates[0]) if self.candidates else set())
        if self.base is not None:
            if len(base_joints) != 3 or len(set(base_joints)) != 3:
                raise ValueError("world base goals require an admitted ordered planar joint triple")
            if names & set(base_joints):
                raise ValueError("world base goals and authored joint goals must be disjoint")
            names.update(base_joints)
        return names

    def resolve(self, current: Mapping[str, float], *, base_mapping: PlanarMapping | None = None,
                base_joints: tuple[str, ...] = ()) -> tuple[Mapping[str, float], ...]:
        names = self.joint_names(base_joints)
        if names - set(current):
            raise ValueError("goalset references unavailable joints")
        base_rows: tuple[Mapping[str, float], ...] = ({},)
        if self.base is not None:
            if base_mapping is None:
                raise ValueError("world base goals require the physical base-to-world mapping")
            converted = []
            for pose in self.base.values():
                x, y, yaw = base_mapping.to_local(pose.row)
                # World headings describe orientation, not an authored winding.
                yaw = current[base_joints[2]] + principal_yaw(yaw - current[base_joints[2]])
                converted.append(dict(zip(base_joints, (x, y, yaw), strict=True)))
            base_rows = tuple(converted)
        sampled = tuple(self.samples)
        sampled_rows = tuple(dict(zip(sampled, values, strict=True)) for values in product(
            *(self.samples[n].values(current[n]) for n in sampled)))
        return tuple(MappingProxyType({**candidate, **sample, **base})
                     for candidate, sample, base in product(self.candidates or ({},), sampled_rows, base_rows))


def decode_joint_goalset(value: object) -> JointGoalSet:
    raw = _closed(value, {"samples", "candidates", "base"}, "joint goalset")
    samples = raw.get("samples", {})
    if not isinstance(samples, Mapping):
        raise ValueError("joint goalset samples must be a mapping")
    decoded = {}
    for name, sample in samples.items():
        item = _closed(sample, {"minimum", "maximum", "count", "reference"}, "joint sample")
        if not {"minimum", "maximum", "count"} <= set(item):
            raise ValueError("joint sample requires minimum, maximum and count")
        decoded[name] = JointSample(**item)  # type: ignore[arg-type]
    candidates = raw.get("candidates", ())
    if not isinstance(candidates, (list, tuple)) or len(candidates) > MAX_GOALS:
        raise ValueError("joint candidates must be an array of at most 256 goals")
    return JointGoalSet(decoded, tuple(_joint_values(row) for row in candidates),
                        decode_planar_goalset(raw["base"]) if "base" in raw else None)


def encode_joint_goalset(value: JointGoalSet) -> dict[str, object]:
    result: dict[str, object] = {}
    if value.samples:
        result["samples"] = {name: asdict(sample) for name, sample in value.samples.items()}
    if value.candidates:
        result["candidates"] = [dict(candidate) for candidate in value.candidates]
    if value.base is not None:
        result["base"] = encode_planar_goalset(value.base)
    return result
