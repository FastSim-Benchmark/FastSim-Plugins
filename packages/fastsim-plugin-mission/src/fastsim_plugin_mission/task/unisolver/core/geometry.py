from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from fastsim_plugin_mission.task.unisolver.core.math import finite_tuple


@dataclass(frozen=True, slots=True)
class Cuboid:
    size: tuple[float, float, float]

    def __post_init__(self) -> None:
        size = finite_tuple(self.size, length=3, name="cuboid size")
        if any(value <= 0.0 for value in size):
            raise ValueError("cuboid size must be positive")
        object.__setattr__(self, "size", size)


@dataclass(frozen=True, slots=True)
class Sphere:
    radius: float

    def __post_init__(self) -> None:
        if not math.isfinite(float(self.radius)) or float(self.radius) <= 0.0:
            raise ValueError("sphere radius must be finite and positive")
        object.__setattr__(self, "radius", float(self.radius))


@dataclass(frozen=True, slots=True)
class Cylinder:
    radius: float
    height: float

    def __post_init__(self) -> None:
        for name in ("radius", "height"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"cylinder {name} must be finite and positive")
            object.__setattr__(self, name, value)


@dataclass(frozen=True, slots=True)
class Capsule:
    radius: float
    base: tuple[float, float, float]
    tip: tuple[float, float, float]

    def __post_init__(self) -> None:
        radius = float(self.radius)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("capsule radius must be finite and positive")
        base = finite_tuple(self.base, length=3, name="capsule base")
        tip = finite_tuple(self.tip, length=3, name="capsule tip")
        if base == tip:
            raise ValueError("capsule base and tip must differ")
        object.__setattr__(self, "radius", radius)
        object.__setattr__(self, "base", base)
        object.__setattr__(self, "tip", tip)


@dataclass(frozen=True, slots=True)
class TriangleMesh:
    """Immutable triangle-mesh asset used by collision backends.

    Mesh topology is submitted only when the collision object is created or
    replaced. Realtime world updates change object or link poses only.
    """

    file_path: str | Path
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    bounding_radius: float = 0.0

    def __post_init__(self) -> None:
        path = str(self.file_path)
        if not path:
            raise ValueError("mesh file_path must be non-empty")
        scale = finite_tuple(self.scale, length=3, name="mesh scale")
        if any(value <= 0.0 for value in scale):
            raise ValueError("mesh scale must be positive")
        bounding_radius = float(self.bounding_radius)
        if not math.isfinite(bounding_radius) or bounding_radius < 0.0:
            raise ValueError("mesh bounding_radius must be finite and non-negative")
        object.__setattr__(self, "file_path", path)
        object.__setattr__(self, "scale", scale)
        object.__setattr__(self, "bounding_radius", bounding_radius)

CollisionShape = Cuboid | Sphere | Cylinder | Capsule | TriangleMesh
