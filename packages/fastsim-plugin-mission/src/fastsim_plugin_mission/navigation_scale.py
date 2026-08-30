"""Locked-Scenario entity scale facts for Mission navigation geometry."""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from types import MappingProxyType

from fastsim.plan import FrozenDict, ImmutableValue

_IDENTITY_SCALE = 1.0
_MISSING = object()
_ENTITY_COLLECTIONS = (
    "articulations",
    "deformables",
    "fluids",
    "lights",
    "objects",
    "robots",
    "sensors",
)


class NavigationScaleError(ValueError):
    """A deterministic rejection of malformed locked entity scale facts."""

    def __init__(self, path: str, message: str) -> None:
        self.path = path
        self.message = message
        super().__init__(f"{path}: {message}")


class NavigationEntityScales(Mapping[str, float]):
    """Immutable uniform root scales keyed by canonical FastSim entity ID.

    The mapping contains every locked Scenario entity inspected by the
    decoder.  Runtime-owned entities, such as simulator-effective geometry,
    have no locked entity record and therefore use :meth:`scale_for`'s exact
    identity default.
    """

    __slots__ = ("_values",)

    def __init__(self, values: Mapping[str, float]) -> None:
        self._values = MappingProxyType(dict(sorted(values.items())))

    def __getitem__(self, entity_id: str) -> float:
        return self._values[entity_id]

    def __iter__(self) -> Iterator[str]:
        return iter(self._values)

    def __len__(self) -> int:
        return len(self._values)

    def scale_for(self, entity_id: str) -> float:
        """Return one entity's uniform root scale, defaulting to identity."""

        if type(entity_id) is not str or not entity_id:
            raise TypeError("navigation scale entity_id must be a non-empty string")
        return self._values.get(entity_id, _IDENTITY_SCALE)


def _uniform_scale(entity: FrozenDict[str, ImmutableValue], path: str) -> float:
    raw = entity.get("scale", _MISSING)
    if raw is _MISSING:
        return _IDENTITY_SCALE
    if type(raw) is not tuple or len(raw) != 3:
        raise NavigationScaleError(f"{path}.scale", "expected an exact three-element tuple")
    values: list[float] = []
    for index, item in enumerate(raw):
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise NavigationScaleError(f"{path}.scale.{index}", "expected a number")
        value = float(item)
        if not math.isfinite(value):
            raise NavigationScaleError(f"{path}.scale.{index}", "must be finite")
        if value <= 0.0:
            raise NavigationScaleError(f"{path}.scale.{index}", "must be positive")
        values.append(value)
    if values[0] != values[1] or values[0] != values[2]:
        raise NavigationScaleError(
            f"{path}.scale",
            "Mission navigation requires a uniform entity root scale",
        )
    return values[0]


def _admit_entity(
    entity: object,
    path: str,
    values: dict[str, float],
) -> None:
    if type(entity) is not FrozenDict:
        raise NavigationScaleError(path, "expected a locked entity object")
    locked = entity
    entity_id = locked.get("id")
    if type(entity_id) is not str or not entity_id:
        raise NavigationScaleError(f"{path}.id", "expected a non-empty canonical entity ID")
    if entity_id in values:
        raise NavigationScaleError(f"{path}.id", f"duplicate canonical entity ID {entity_id!r}")
    values[entity_id] = _uniform_scale(locked, path)


def decode_navigation_entity_scales(
    scene: FrozenDict[str, ImmutableValue],
) -> NavigationEntityScales:
    """Decode canonical entity IDs and immutable root scales from locked Scene.

    No navigation-specific YAML is consulted.  Missing per-entity ``scale``
    fields are the exact identity scale.  Non-uniform root scale is rejected:
    composing it through rotated child geometry can introduce shear, which the
    current Mission rigid ``Pose + scale_xyz`` projection cannot represent
    safely.
    """

    if type(scene) is not FrozenDict:
        raise NavigationScaleError("scene", "expected the locked Scene FrozenDict")
    values: dict[str, float] = {}

    environment = scene.get("environment", _MISSING)
    if environment is not _MISSING:
        _admit_entity(environment, "scene.environment", values)

    for collection_name in _ENTITY_COLLECTIONS:
        collection = scene.get(collection_name, _MISSING)
        if collection is _MISSING:
            continue
        if type(collection) is not FrozenDict:
            raise NavigationScaleError(f"scene.{collection_name}", "expected a locked entity collection")
        for authored_name, entity in collection.items():
            if type(authored_name) is not str or not authored_name:
                raise NavigationScaleError(
                    f"scene.{collection_name}",
                    "entity collection keys must be non-empty strings",
                )
            _admit_entity(entity, f"scene.{collection_name}.{authored_name}", values)

    return NavigationEntityScales(values)


__all__ = [
    "NavigationEntityScales",
    "NavigationScaleError",
    "decode_navigation_entity_scales",
]
