"""Entity inspection assembled exclusively from public scene-query values."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any, cast

from fastsim.api.scene import SceneCatalogSnapshot, SceneQuery, SceneStateSnapshot

from .errors import InteractiveDebugError
from .expressions import freeze_debug_value, pointer_segments
from .model import EntityInspection, WatchDefinition


@dataclass(frozen=True, slots=True)
class SceneWatchPlan:
    """Smallest correct public scene query needed by a watch set."""

    required: bool
    metadata_only: bool
    query: SceneQuery | None


_SCENE_METADATA_FIELDS = frozenset({"generation", "run_id", "sim_time_s", "tick"})


def scene_query_for_entity(entity_id: str) -> SceneQuery:
    if type(entity_id) is not str or not entity_id or len(entity_id) > 1024:
        raise InteractiveDebugError("INVALID_ENTITY_ID", "entity_id must be a bounded non-empty string")
    try:
        return SceneQuery(entity_ids=(entity_id,))
    except (TypeError, ValueError) as error:
        raise InteractiveDebugError("INVALID_ENTITY_ID", str(error)[:1024]) from None


def scene_watch_plan(watches: tuple[WatchDefinition, ...], *, full_scene: bool = False) -> SceneWatchPlan:
    """Compile watch paths into a selective query.

    Global scene roots and attachment reads require the full scene. Entity-rooted
    pointers are intersected into one entity query. Stamp-only watches consume the
    scene delta envelope and do not require catalog reconstruction.
    """

    if full_scene:
        return SceneWatchPlan(required=True, metadata_only=False, query=SceneQuery())
    required = False
    full = False
    entity_ids: set[str] = set()
    for watch in watches:
        segments = pointer_segments(watch.path)
        if not segments or segments[0] != "scene":
            continue
        required = True
        if len(segments) == 2 and segments[1] in _SCENE_METADATA_FIELDS:
            continue
        if len(segments) >= 3 and segments[1] == "entities" and segments[2]:
            entity_ids.add(segments[2])
            continue
        full = True
    if not required:
        return SceneWatchPlan(required=False, metadata_only=False, query=None)
    if full:
        return SceneWatchPlan(required=True, metadata_only=False, query=SceneQuery())
    if entity_ids:
        return SceneWatchPlan(
            required=True,
            metadata_only=False,
            query=SceneQuery(entity_ids=tuple(sorted(entity_ids, key=str.encode))),
        )
    # SceneQuery has no metadata-only flag. An intentionally reserved kind keeps
    # delta/state payloads empty while preserving their committed stamp envelope.
    # A provider that happens to expose this kind remains correct; it only sends
    # extra ignored entity data.
    return SceneWatchPlan(
        required=True,
        metadata_only=True,
        query=SceneQuery(kinds=("fastsim_debug_metadata_only",)),
    )


def scene_metadata_document(value: object) -> Mapping[str, object]:
    """Build the watch document from a state snapshot or delta envelope only."""

    run_id = _field(value, "run_id")
    generation = _field(value, "generation")
    tick = _field(value, "sim_tick", fallback="tick")
    sim_time_s = _field(value, "sim_time_s")
    if type(run_id) is not str or type(generation) is not int or type(tick) is not int:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "scene stamp envelope is invalid")
    if type(sim_time_s) not in {int, float}:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "scene time envelope is invalid")
    return MappingProxyType(
        {
            "run_id": run_id,
            "generation": generation,
            "tick": tick,
            "sim_time_s": float(cast(int | float, sim_time_s)),
            "entities": MappingProxyType({}),
            "attachments": (),
        }
    )


def _field(value: object, name: str, *, fallback: str | None = None) -> object:
    if isinstance(value, Mapping):
        result = value.get(name)
        return value.get(fallback) if result is None and fallback is not None else result
    result = getattr(value, name, None)
    return getattr(value, fallback, None) if result is None and fallback is not None else result


def scene_document(catalog: object, state: object) -> Mapping[str, object]:
    """Build the stable document addressed by JSON Pointer watches."""

    if not isinstance(catalog, SceneCatalogSnapshot) or not isinstance(state, SceneStateSnapshot):
        # Tests and compatible public facades may supply dataclasses with the same
        # public fields. Shape access remains read-only and conversion is bounded.
        required_catalog = ("run_id", "generation", "entities", "links", "articulations")
        required_state = (
            "run_id",
            "generation",
            "sim_tick",
            "sim_time_s",
            "entity_states",
            "link_states",
            "articulation_states",
            "attachments",
        )
        if any(not hasattr(catalog, name) for name in required_catalog) or any(
            not hasattr(state, name) for name in required_state
        ):
            raise InteractiveDebugError(
                "SCENE_CONTRACT_INVALID",
                "scene inspection requires public SceneCatalogSnapshot and SceneStateSnapshot values",
            )
    catalog_value = cast(Any, catalog)
    state_value = cast(Any, state)

    entity_states = {item.entity_id: item for item in state_value.entity_states}
    articulation_descriptors = {item.entity_id: item for item in catalog_value.articulations}
    articulation_states = {item.entity_id: item for item in state_value.articulation_states}
    links_by_entity: dict[str, list[Any]] = {}
    for link in catalog_value.links:
        links_by_entity.setdefault(link.entity_id, []).append(link)
    link_states = {item.link_id: item for item in state_value.link_states}

    entities: dict[str, object] = {}
    for descriptor in catalog_value.entities:
        links: dict[str, object] = {}
        for link in links_by_entity.get(descriptor.entity_id, ()):
            links[link.link_id] = MappingProxyType(
                {
                    "descriptor": freeze_debug_value(link),
                    "state": freeze_debug_value(link_states[link.link_id]) if link.link_id in link_states else None,
                }
            )
        articulation_descriptor = articulation_descriptors.get(descriptor.entity_id)
        articulation_state = articulation_states.get(descriptor.entity_id)
        articulation = None
        if articulation_descriptor is not None or articulation_state is not None:
            articulation = MappingProxyType(
                {
                    "descriptor": (
                        freeze_debug_value(articulation_descriptor) if articulation_descriptor is not None else None
                    ),
                    "state": freeze_debug_value(articulation_state) if articulation_state is not None else None,
                }
            )
        entities[descriptor.entity_id] = MappingProxyType(
            {
                "descriptor": freeze_debug_value(descriptor),
                "state": (
                    freeze_debug_value(entity_states[descriptor.entity_id])
                    if descriptor.entity_id in entity_states
                    else None
                ),
                "links": MappingProxyType(dict(sorted(links.items(), key=lambda item: item[0].encode()))),
                "articulation": articulation,
            }
        )
    return MappingProxyType(
        {
            "run_id": state_value.run_id,
            "generation": state_value.generation,
            "tick": state_value.sim_tick,
            "sim_time_s": state_value.sim_time_s,
            "entities": MappingProxyType(dict(sorted(entities.items(), key=lambda item: item[0].encode()))),
            "attachments": freeze_debug_value(state_value.attachments),
        }
    )


def entity_inspection(
    catalog: object,
    state: object,
    entity_id: str,
    *,
    expected_kind: str | None = None,
    require_articulation: bool = False,
) -> EntityInspection:
    document = scene_document(catalog, state)
    entities = document["entities"]
    assert isinstance(entities, Mapping)
    entity = entities.get(entity_id)
    if not isinstance(entity, Mapping):
        choices = tuple(str(item) for item in entities)
        raise InteractiveDebugError(
            "ENTITY_NOT_FOUND",
            f"scene entity {entity_id!r} was not found",
            choices=choices,
        )
    descriptor = entity["descriptor"]
    assert isinstance(descriptor, Mapping)
    kind = descriptor.get("kind")
    if type(kind) is not str:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "entity descriptor has no exact kind")
    if expected_kind is not None and kind != expected_kind:
        raise InteractiveDebugError(
            "ENTITY_KIND_MISMATCH",
            f"scene entity {entity_id!r} is kind {kind!r}, expected {expected_kind!r}",
            choices=(kind,),
        )
    articulation = entity.get("articulation")
    if require_articulation and not isinstance(articulation, Mapping):
        raise InteractiveDebugError(
            "ARTICULATION_NOT_FOUND",
            f"scene entity {entity_id!r} has no public articulation descriptor or state",
        )
    dynamic_state = entity.get("state")
    generation = document["generation"]
    tick = document["tick"]
    if type(generation) is not int or type(tick) is not int:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "scene state stamp is invalid")
    return EntityInspection(
        entity_id=entity_id,
        kind=kind,
        generation=generation,
        tick=tick,
        descriptor=descriptor,
        state=dynamic_state if isinstance(dynamic_state, Mapping) else None,
        articulation=articulation if isinstance(articulation, Mapping) else None,
    )


__all__ = (
    "SceneWatchPlan",
    "entity_inspection",
    "scene_document",
    "scene_metadata_document",
    "scene_query_for_entity",
    "scene_watch_plan",
)
