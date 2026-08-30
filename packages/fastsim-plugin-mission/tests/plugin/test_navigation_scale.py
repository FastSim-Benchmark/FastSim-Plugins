from __future__ import annotations

from collections.abc import Mapping
from typing import cast

import pytest
from fastsim.plan import FrozenDict, ImmutableValue

from fastsim_plugin_mission.navigation_scale import (
    NavigationScaleError,
    decode_navigation_entity_scales,
)

_MISSING = object()


def _entity(entity_id: object, scale: object = _MISSING) -> FrozenDict[str, ImmutableValue]:
    values: dict[str, object] = {"id": entity_id}
    if scale is not _MISSING:
        values["scale"] = scale
    return FrozenDict(cast(Mapping[str, ImmutableValue], values))


def _scene(
    *,
    environment: object | None = None,
    articulations: Mapping[str, object] | None = None,
    deformables: Mapping[str, object] | None = None,
    fluids: Mapping[str, object] | None = None,
    lights: Mapping[str, object] | None = None,
    objects: Mapping[str, object] | None = None,
    robots: Mapping[str, object] | None = None,
    sensors: Mapping[str, object] | None = None,
) -> FrozenDict[str, ImmutableValue]:
    values: dict[str, object] = {}
    if environment is not None:
        values["environment"] = environment
    for name, collection in (
        ("articulations", articulations),
        ("deformables", deformables),
        ("fluids", fluids),
        ("lights", lights),
        ("objects", objects),
        ("robots", robots),
        ("sensors", sensors),
    ):
        if collection is not None:
            values[name] = FrozenDict(cast(Mapping[str, ImmutableValue], collection))
    return FrozenDict(cast(Mapping[str, ImmutableValue], values))


def test_decodes_every_normative_scene_collection_by_canonical_entity_id() -> None:
    scene = _scene(
        environment=_entity("environment"),
        articulations={"dishwasher_a": _entity("articulations.dishwasher_a", (2.0, 2.0, 2.0))},
        deformables={"cloth_a": _entity("deformables.cloth_a", (0.5, 0.5, 0.5))},
        fluids={"water_a": _entity("fluids.water_a", (1, 1, 1))},
        lights={"light_a": _entity("lights.light_a", (1.0, 1.0, 1.0))},
        objects={
            "dish_a": _entity("objects.dish_a", (0.1, 0.1, 0.1)),
            "fork_a": _entity("objects.fork_a", (0.12, 0.12, 0.12)),
        },
        robots={"g2": _entity("robots.g2", (1.0, 1.0, 1.0))},
        sensors={"camera_a": _entity("sensors.camera_a", (3.0, 3.0, 3.0))},
    )

    scales = decode_navigation_entity_scales(scene)

    assert dict(scales) == {
        "articulations.dishwasher_a": 2.0,
        "deformables.cloth_a": 0.5,
        "environment": 1.0,
        "fluids.water_a": 1.0,
        "lights.light_a": 1.0,
        "objects.dish_a": 0.1,
        "objects.fork_a": 0.12,
        "robots.g2": 1.0,
        "sensors.camera_a": 3.0,
    }
    assert tuple(scales) == tuple(sorted(scales))


def test_missing_scale_and_runtime_owned_entity_use_exact_identity() -> None:
    scales = decode_navigation_entity_scales(_scene(objects={"dish_a": _entity("objects.dish_a")}))

    assert scales["objects.dish_a"] == 1.0
    assert scales.scale_for("objects.dish_a") == 1.0
    assert scales.scale_for("__simulator_effective__") == 1.0


def test_result_is_read_only() -> None:
    scales = decode_navigation_entity_scales(_scene(objects={"dish_a": _entity("objects.dish_a", (0.1, 0.1, 0.1))}))

    with pytest.raises(TypeError):
        cast(dict[str, float], scales)["objects.dish_a"] = 1.0


@pytest.mark.parametrize(
    ("scale", "path", "message"),
    (
        ((True, 1.0, 1.0), "scene.objects.dish_a.scale.0", "expected a number"),
        ((float("nan"), 1.0, 1.0), "scene.objects.dish_a.scale.0", "must be finite"),
        ((float("inf"), 1.0, 1.0), "scene.objects.dish_a.scale.0", "must be finite"),
        ((0.0, 0.0, 0.0), "scene.objects.dish_a.scale.0", "must be positive"),
        ((-1.0, -1.0, -1.0), "scene.objects.dish_a.scale.0", "must be positive"),
        ((1.0, 2.0, 1.0), "scene.objects.dish_a.scale", "requires a uniform"),
        ((1.0, 1.0), "scene.objects.dish_a.scale", "three-element tuple"),
        ([1.0, 1.0, 1.0], "scene.objects.dish_a.scale", "three-element tuple"),
        (("1", "1", "1"), "scene.objects.dish_a.scale.0", "expected a number"),
    ),
)
def test_rejects_scale_values_that_cannot_be_projected_safely(
    scale: object,
    path: str,
    message: str,
) -> None:
    scene = _scene(objects={"dish_a": _entity("objects.dish_a", scale)})

    with pytest.raises(NavigationScaleError, match=message) as caught:
        decode_navigation_entity_scales(scene)

    assert caught.value.path == path


def test_rejects_duplicate_canonical_entity_ids_across_collections() -> None:
    scene = _scene(
        objects={"dish_a": _entity("shared.entity", (0.1, 0.1, 0.1))},
        robots={"g2": _entity("shared.entity", (1.0, 1.0, 1.0))},
    )

    with pytest.raises(NavigationScaleError, match="duplicate canonical entity ID") as caught:
        decode_navigation_entity_scales(scene)

    assert caught.value.path == "scene.robots.g2.id"


@pytest.mark.parametrize("entity_id", (None, True, ""))
def test_rejects_missing_or_non_string_canonical_entity_id(entity_id: object) -> None:
    scene = _scene(objects={"dish_a": _entity(entity_id, (1.0, 1.0, 1.0))})

    with pytest.raises(NavigationScaleError, match="canonical entity ID") as caught:
        decode_navigation_entity_scales(scene)

    assert caught.value.path == "scene.objects.dish_a.id"


def test_rejects_non_locked_scene_or_collection_shapes() -> None:
    with pytest.raises(NavigationScaleError, match="locked Scene FrozenDict"):
        decode_navigation_entity_scales(cast(FrozenDict[str, ImmutableValue], {}))

    malformed = FrozenDict({"objects": cast(ImmutableValue, ("not", "a", "mapping"))})
    with pytest.raises(NavigationScaleError, match="locked entity collection") as caught:
        decode_navigation_entity_scales(malformed)

    assert caught.value.path == "scene.objects"


@pytest.mark.parametrize("entity_id", ("", cast(str, True)))
def test_identity_lookup_rejects_non_canonical_entity_id(entity_id: str) -> None:
    scales = decode_navigation_entity_scales(_scene())

    with pytest.raises(TypeError, match="non-empty string"):
        scales.scale_for(entity_id)
