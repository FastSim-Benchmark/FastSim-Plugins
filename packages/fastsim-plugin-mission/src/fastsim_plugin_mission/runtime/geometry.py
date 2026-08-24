"""Project-owned exact-revision geometry values and transformations."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, TypeAlias

from fastsim_plugin_mission.runtime.errors import RuntimeServiceError
from fastsim_plugin_mission.task.ports.models import StateRevision
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.core import (
    Capsule,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    Cylinder,
    FrameId,
    Pose,
    Sphere,
    Transform,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.navigation import MultiPolygonFootprint


class GeometrySnapshotErrorCode(StrEnum):
    INVALID_REQUEST = "invalid_request"
    OBSERVATION_MISMATCH = "observation_mismatch"
    REVISION_MISMATCH = "revision_mismatch"
    SEQUENCE_REGRESSION = "sequence_regression"
    MODEL_INVALID = "model_invalid"
    MODEL_MISSING = "model_missing"
    MODEL_CONFLICT = "model_conflict"
    STATE_INVALID = "state_invalid"
    STATE_MISSING = "state_missing"
    LINK_MISMATCH = "link_mismatch"
    FRAME_MISMATCH = "frame_mismatch"
    ROBOT_MISSING = "robot_missing"
    ATTACHMENT_INVALID = "attachment_invalid"


@dataclass(frozen=True, slots=True)
class GeometrySnapshotError:
    code: GeometrySnapshotErrorCode
    message: str
    entity_id: str | None = None
    source_revision: StateRevision | None = None


@dataclass(frozen=True, slots=True)
class GeometryModelToken:
    entity_id: str
    geometry_revision: StateRevision
    sha256: str


@dataclass(frozen=True, slots=True)
class GeometryLinkModel:
    """Immutable collision elements fixed in one entity-link frame."""

    link_id: str
    collisions: tuple[CollisionElement, ...]


@dataclass(frozen=True, slots=True)
class GeometryEntityModel:
    """Static entity geometry cached independently from live poses."""

    entity_id: str
    geometry_revision: StateRevision
    sha256: str
    links: tuple[GeometryLinkModel, ...]
    collision_enabled: bool = True

    @property
    def token(self) -> GeometryModelToken:
        return GeometryModelToken(
            entity_id=self.entity_id,
            geometry_revision=self.geometry_revision,
            sha256=self.sha256,
        )


@dataclass(frozen=True, slots=True)
class GeometryLinkState:
    link_id: str
    world_pose: Pose


@dataclass(frozen=True, slots=True)
class GeometryEntityState:
    """One entity root and all link poses sampled at one world revision."""

    entity_id: str
    world_pose: Pose
    links: tuple[GeometryLinkState, ...]


@dataclass(frozen=True, slots=True)
class GeometryAttachment:
    """Task-observed object that moves rigidly with one robot link."""

    object_entity_id: str
    robot_entity_id: str
    robot_link: str | None


@dataclass(frozen=True, slots=True)
class GeometrySnapshotRequest:
    observation_id: int | str
    generation: int
    source_revision: StateRevision
    entity_ids: tuple[str, ...]
    known_models: tuple[GeometryModelToken, ...] = ()


@dataclass(frozen=True, slots=True)
class GeometryServiceSnapshot:
    """Batch Geometry service response with model deltas and complete poses."""

    observation_id: int | str
    generation: int
    source_revision: StateRevision
    sequence: int
    models: tuple[GeometryEntityModel, ...]
    states: tuple[GeometryEntityState, ...]


@dataclass(frozen=True, slots=True)
class GeometryPlanningSnapshot:
    """Complete immutable geometry value passed to one Planner solve."""

    observation_id: int | str
    generation: int
    source_revision: StateRevision
    sequence: int
    world: CollisionWorld
    model_tokens: tuple[GeometryModelToken, ...]
    robot_entity_id: str
    attachments: tuple[GeometryAttachment, ...]
    navigation_footprint: MultiPolygonFootprint | None = None


@dataclass(frozen=True, slots=True)
class GeometryModelCache:
    """Episode-local immutable cache of static geometry models."""

    models: tuple[GeometryEntityModel, ...] = ()
    last_sequence: int | None = None
    generation: int | None = None


@dataclass(frozen=True, slots=True)
class GeometrySnapshotUpdate:
    cache: GeometryModelCache
    snapshot: GeometryPlanningSnapshot


class GeometryAdapterPort(Protocol):
    async def snapshot(
        self,
        request: GeometrySnapshotRequest,
    ) -> Result[GeometryServiceSnapshot, RuntimeServiceError]: ...


def _error(
    code: GeometrySnapshotErrorCode,
    message: str,
    *,
    entity_id: str | None = None,
    source_revision: StateRevision | None = None,
) -> Err[GeometrySnapshotError]:
    return Err(GeometrySnapshotError(code, message, entity_id, source_revision))


def _valid_identity(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, str)):
        return False
    if isinstance(value, int):
        return value >= 0
    return bool(value.strip())


def _valid_revision(value: object) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, int):
        return value >= 0
    return isinstance(value, str) and bool(value.strip())


def _valid_sha256(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


def _validate_token(
    token: GeometryModelToken,
    requested: frozenset[str],
) -> Result[None, GeometrySnapshotError]:
    if (
        not isinstance(token.entity_id, str)
        or not token.entity_id.strip()
        or token.entity_id not in requested
        or not _valid_revision(token.geometry_revision)
        or not _valid_sha256(token.sha256)
    ):
        return _error(
            GeometrySnapshotErrorCode.INVALID_REQUEST,
            "known geometry model token is invalid or outside the request",
            entity_id=token.entity_id,
        )
    return Ok(None)


def build_geometry_snapshot_request(
    *,
    observation_id: int | str,
    generation: int,
    source_revision: StateRevision,
    entity_ids: tuple[str, ...],
    cache: GeometryModelCache,
) -> Result[GeometrySnapshotRequest, GeometrySnapshotError]:
    """Build a strict batch request and advertise reusable static models."""

    ids = tuple(entity_ids)
    cached = cache.models if isinstance(cache, GeometryModelCache) else ()
    if (
        not _valid_identity(observation_id)
        or isinstance(generation, bool)
        or not isinstance(generation, int)
        or generation < 0
        or not _valid_revision(source_revision)
        or not ids
        or any(
            not isinstance(entity_id, str) or not entity_id.strip()
            for entity_id in ids
        )
        or len(ids) != len(set(ids))
        or not isinstance(cache, GeometryModelCache)
        or not isinstance(cached, tuple)
        or any(not isinstance(model, GeometryEntityModel) for model in cached)
        or len(tuple(model.entity_id for model in cached))
        != len({model.entity_id for model in cached})
        or (
            cache.last_sequence is not None
            and (
                isinstance(cache.last_sequence, bool)
                or not isinstance(cache.last_sequence, int)
                or cache.last_sequence < 0
            )
        )
        or (
            cache.generation is not None
            and (
                isinstance(cache.generation, bool)
                or not isinstance(cache.generation, int)
                or cache.generation < 0
            )
        )
        or (
            cache.generation is None
            and (bool(cached) or cache.last_sequence is not None)
        )
    ):
        return _error(
            GeometrySnapshotErrorCode.INVALID_REQUEST,
            "geometry request requires a valid observation and unique entity IDs",
            source_revision=source_revision,
        )
    requested = frozenset(ids)
    reusable = cached if cache.generation == generation else ()
    known = tuple(
        sorted(
            (
                model.token
                for model in reusable
                if model.entity_id in requested
            ),
            key=lambda token: token.entity_id,
        )
    )
    for token in known:
        validation = _validate_token(token, requested)
        match validation:
            case Err(error):
                return Err(error)
            case Ok():
                pass
    return Ok(
        GeometrySnapshotRequest(
            observation_id=observation_id,
            generation=generation,
            source_revision=source_revision,
            entity_ids=tuple(sorted(ids)),
            known_models=known,
        )
    )


def _validate_model(
    model: GeometryEntityModel,
    requested: frozenset[str],
) -> Result[None, GeometrySnapshotError]:
    if (
        not isinstance(model.entity_id, str)
        or not model.entity_id.strip()
        or model.entity_id not in requested
        or not _valid_revision(model.geometry_revision)
        or not _valid_sha256(model.sha256)
        or not isinstance(model.collision_enabled, bool)
    ):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry model identity, revision, digest, or collision state is invalid",
            entity_id=model.entity_id,
        )
    if not isinstance(model.links, tuple):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry model links must be an immutable tuple",
            entity_id=model.entity_id,
        )
    links = model.links
    if any(not isinstance(link, GeometryLinkModel) for link in links):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry model links must be GeometryLinkModel values",
            entity_id=model.entity_id,
        )
    link_ids = tuple(link.link_id for link in links)
    if (
        any(
            not isinstance(link_id, str) or not link_id.strip()
            for link_id in link_ids
        )
        or len(link_ids) != len(set(link_ids))
    ):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry model links must have unique non-empty IDs",
            entity_id=model.entity_id,
        )
    if any(not isinstance(link.collisions, tuple) for link in links):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry link collisions must be immutable tuples",
            entity_id=model.entity_id,
        )
    collisions = tuple(
        collision
        for link in links
        for collision in link.collisions
    )
    if any(not isinstance(collision, CollisionElement) for collision in collisions):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "geometry links must contain CollisionElement values",
            entity_id=model.entity_id,
        )
    if any(
        not isinstance(collision.collision_id, str)
        or not collision.collision_id.strip()
        or not isinstance(
            collision.geometry,
            (Cuboid, Sphere, Cylinder, Capsule, TriangleMesh),
        )
        or not isinstance(collision.local_pose, Transform)
        for collision in collisions
    ):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "collision identity, shape, or local pose is invalid",
            entity_id=model.entity_id,
        )
    collision_ids = tuple(collision.collision_id for collision in collisions)
    if (
        len(collision_ids) != len(set(collision_ids))
        or (model.collision_enabled and not collisions)
        or (not model.collision_enabled and bool(collisions))
    ):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "enabled geometry requires unique collision elements; disabled geometry requires none",
            entity_id=model.entity_id,
        )
    return Ok(None)


def _merge_models(
    request: GeometrySnapshotRequest,
    response: GeometryServiceSnapshot,
    cache: GeometryModelCache,
) -> Result[dict[str, GeometryEntityModel], GeometrySnapshotError]:
    requested = frozenset(request.entity_ids)
    updates = response.models
    if any(not isinstance(model, GeometryEntityModel) for model in updates):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "Geometry service model updates must be GeometryEntityModel values",
            source_revision=response.source_revision,
        )
    update_ids = tuple(model.entity_id for model in updates)
    if len(update_ids) != len(set(update_ids)):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "Geometry service returned duplicate model updates",
            source_revision=response.source_revision,
        )
    cached = cache.models if cache.generation == response.generation else ()
    if any(not isinstance(model, GeometryEntityModel) for model in cached):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "Geometry model cache contains an invalid value",
            source_revision=response.source_revision,
        )
    cached_ids = tuple(model.entity_id for model in cached)
    if len(cached_ids) != len(set(cached_ids)):
        return _error(
            GeometrySnapshotErrorCode.MODEL_INVALID,
            "Geometry model cache contains duplicate entity models",
            source_revision=response.source_revision,
        )
    models: dict[str, GeometryEntityModel] = {}
    for model in cached:
        if model.entity_id not in requested:
            continue
        validation = _validate_model(model, requested)
        match validation:
            case Err(error):
                return Err(error)
            case Ok():
                models[model.entity_id] = model
    for model in updates:
        validation = _validate_model(model, requested)
        match validation:
            case Err(error):
                return Err(error)
            case Ok():
                pass
        current = models.get(model.entity_id)
        if (
            current is not None
            and current.geometry_revision == model.geometry_revision
            and current != model
        ):
            return _error(
                GeometrySnapshotErrorCode.MODEL_CONFLICT,
                "Geometry service changed a model without changing its revision",
                entity_id=model.entity_id,
                source_revision=response.source_revision,
            )
        models[model.entity_id] = model
    missing = tuple(sorted(requested - set(models)))
    if missing:
        return _error(
            GeometrySnapshotErrorCode.MODEL_MISSING,
            "Geometry service omitted an entity model not present in the cache",
            entity_id=missing[0],
            source_revision=response.source_revision,
        )
    return Ok(models)


def _validate_states(
    request: GeometrySnapshotRequest,
    response: GeometryServiceSnapshot,
    models: dict[str, GeometryEntityModel],
) -> Result[tuple[GeometryEntityState, ...], GeometrySnapshotError]:
    states = response.states
    if any(not isinstance(state, GeometryEntityState) for state in states):
        return _error(
            GeometrySnapshotErrorCode.STATE_INVALID,
            "Geometry service states must be GeometryEntityState values",
            source_revision=response.source_revision,
        )
    state_ids = tuple(state.entity_id for state in states)
    requested = frozenset(request.entity_ids)
    if len(state_ids) != len(set(state_ids)):
        return _error(
            GeometrySnapshotErrorCode.STATE_INVALID,
            "Geometry service returned duplicate entity states",
            source_revision=response.source_revision,
        )
    missing = tuple(sorted(requested - set(state_ids)))
    extra = tuple(sorted(set(state_ids) - requested))
    if missing or extra:
        return _error(
            (
                GeometrySnapshotErrorCode.STATE_MISSING
                if missing
                else GeometrySnapshotErrorCode.STATE_INVALID
            ),
            "Geometry service must return exactly one live state for every requested entity",
            entity_id=(missing or extra)[0],
            source_revision=response.source_revision,
        )
    frame_id: FrameId | None = None
    collision_ids: set[str] = set()
    for state in states:
        if (
            not isinstance(state, GeometryEntityState)
            or not isinstance(state.entity_id, str)
            or not state.entity_id.strip()
            or not isinstance(state.world_pose, Pose)
        ):
            return _error(
                GeometrySnapshotErrorCode.STATE_INVALID,
                "geometry entity state identity or root pose is invalid",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        if not isinstance(state.links, tuple):
            return _error(
                GeometrySnapshotErrorCode.STATE_INVALID,
                "geometry entity links must be an immutable tuple",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        links = state.links
        if any(not isinstance(link, GeometryLinkState) for link in links):
            return _error(
                GeometrySnapshotErrorCode.STATE_INVALID,
                "geometry entity links must be GeometryLinkState values",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        link_ids = tuple(link.link_id for link in links)
        model = models[state.entity_id]
        expected_links = frozenset(link.link_id for link in model.links)
        if (
            len(link_ids) != len(set(link_ids))
            or frozenset(link_ids) != expected_links
        ):
            return _error(
                GeometrySnapshotErrorCode.LINK_MISMATCH,
                "live link poses must exactly match the cached geometry model",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        state_frames = (
            state.world_pose.frame_id,
            *(link.world_pose.frame_id for link in links if isinstance(link.world_pose, Pose)),
        )
        if len(state_frames) != len(links) + 1 or len(set(state_frames)) != 1:
            return _error(
                GeometrySnapshotErrorCode.FRAME_MISMATCH,
                "entity root and link poses must use one world frame",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        if frame_id is None:
            frame_id = state.world_pose.frame_id
        elif frame_id != state.world_pose.frame_id:
            return _error(
                GeometrySnapshotErrorCode.FRAME_MISMATCH,
                "all geometry entities must use one world frame",
                entity_id=state.entity_id,
                source_revision=response.source_revision,
            )
        for link_model in model.links:
            for collision in link_model.collisions:
                if collision.collision_id in collision_ids:
                    return _error(
                        GeometrySnapshotErrorCode.MODEL_CONFLICT,
                        "collision IDs must be unique across the requested geometry world",
                        entity_id=state.entity_id,
                        source_revision=response.source_revision,
                    )
                collision_ids.add(collision.collision_id)
    return Ok(tuple(sorted(states, key=lambda state: state.entity_id)))


def _collision_world(
    *,
    sequence: int,
    states: tuple[GeometryEntityState, ...],
    models: dict[str, GeometryEntityModel],
) -> CollisionWorld:
    frame_id = states[0].world_pose.frame_id
    objects = []
    for state in states:
        state_links = {link.link_id: link for link in state.links}
        model = models[state.entity_id]
        links = tuple(
            CollisionLink(
                link_id=link.link_id,
                collisions=link.collisions,
                object_from_link=state_links[link.link_id].world_pose.relative_to(
                    state.world_pose
                ),
                revision=sequence,
            )
            for link in model.links
        )
        objects.append(
            CollisionObject(
                object_id=state.entity_id,
                pose=state.world_pose,
                links=links,
                revision=sequence,
            )
        )
    return CollisionWorld(frame_id, sequence, tuple(objects))


def _validate_planning_selection(
    *,
    request: GeometrySnapshotRequest,
    response: GeometryServiceSnapshot,
    robot_entity_id: str,
    attachments: tuple[GeometryAttachment, ...],
) -> Result[None, GeometrySnapshotError]:
    requested = frozenset(request.entity_ids)
    if (
        not isinstance(robot_entity_id, str)
        or not robot_entity_id.strip()
        or robot_entity_id not in requested
    ):
        return _error(
            GeometrySnapshotErrorCode.ROBOT_MISSING,
            "planning robot is not present in the Geometry request",
            entity_id=robot_entity_id,
            source_revision=response.source_revision,
        )
    if any(not isinstance(item, GeometryAttachment) for item in attachments):
        return _error(
            GeometrySnapshotErrorCode.ATTACHMENT_INVALID,
            "planning attachments must be GeometryAttachment values",
            source_revision=response.source_revision,
        )
    object_ids = tuple(item.object_entity_id for item in attachments)
    if len(object_ids) != len(set(object_ids)):
        return _error(
            GeometrySnapshotErrorCode.ATTACHMENT_INVALID,
            "an object can be attached to the planning robot only once",
            source_revision=response.source_revision,
        )
    for item in attachments:
        if (
            not isinstance(item.object_entity_id, str)
            or not item.object_entity_id.strip()
            or item.object_entity_id not in requested
            or item.object_entity_id == robot_entity_id
            or item.robot_entity_id != robot_entity_id
            or (
                item.robot_link is not None
                and (
                    not isinstance(item.robot_link, str)
                    or not item.robot_link.strip()
                )
            )
        ):
            return _error(
                GeometrySnapshotErrorCode.ATTACHMENT_INVALID,
                "attachment identity, robot, or link is invalid for this solve",
                entity_id=item.object_entity_id,
                source_revision=response.source_revision,
            )
    return Ok(None)


def materialize_geometry_snapshot(
    request: GeometrySnapshotRequest,
    response: GeometryServiceSnapshot,
    cache: GeometryModelCache,
    *,
    robot_entity_id: str,
    attachments: tuple[GeometryAttachment, ...] = (),
) -> Result[GeometrySnapshotUpdate, GeometrySnapshotError]:
    """Validate one service response and atomically replace the static cache."""

    if (
        not isinstance(cache, GeometryModelCache)
        or (
            cache.generation is None
            and (bool(cache.models) or cache.last_sequence is not None)
        )
    ):
        return _error(
            GeometrySnapshotErrorCode.INVALID_REQUEST,
            "geometry cache state requires an explicit reset generation",
            source_revision=response.source_revision,
        )
    if not isinstance(response.models, tuple) or not isinstance(response.states, tuple):
        return _error(
            GeometrySnapshotErrorCode.STATE_INVALID,
            "Geometry service models and states must be immutable tuples",
            source_revision=response.source_revision,
        )
    if not isinstance(attachments, tuple):
        return _error(
            GeometrySnapshotErrorCode.ATTACHMENT_INVALID,
            "planning attachments must be an immutable tuple",
            source_revision=response.source_revision,
        )
    if (
        response.observation_id != request.observation_id
        or response.generation != request.generation
    ):
        return _error(
            GeometrySnapshotErrorCode.OBSERVATION_MISMATCH,
            "Geometry snapshot belongs to a different Observation",
            source_revision=response.source_revision,
        )
    if response.source_revision != request.source_revision:
        return _error(
            GeometrySnapshotErrorCode.REVISION_MISMATCH,
            "Geometry snapshot revision does not match the planning Observation",
            source_revision=response.source_revision,
        )
    if (
        isinstance(response.sequence, bool)
        or not isinstance(response.sequence, int)
        or response.sequence < 0
    ):
        return _error(
            GeometrySnapshotErrorCode.STATE_INVALID,
            "Geometry snapshot sequence must be a non-negative integer",
            source_revision=response.source_revision,
        )
    if (
        cache.generation == response.generation
        and cache.last_sequence is not None
        and response.sequence < cache.last_sequence
    ):
        return _error(
            GeometrySnapshotErrorCode.SEQUENCE_REGRESSION,
            "Geometry snapshot sequence regressed",
            source_revision=response.source_revision,
        )
    merged = _merge_models(request, response, cache)
    match merged:
        case Err(error):
            return Err(error)
        case Ok(models):
            pass
    states_result = _validate_states(request, response, models)
    match states_result:
        case Err(error):
            return Err(error)
        case Ok(states):
            pass
    selection_result = _validate_planning_selection(
        request=request,
        response=response,
        robot_entity_id=robot_entity_id,
        attachments=attachments,
    )
    match selection_result:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    world = _collision_world(
        sequence=response.sequence,
        states=states,
        models=models,
    )
    cached_models = tuple(sorted(models.values(), key=lambda model: model.entity_id))
    selected_tokens = tuple(
        models[entity_id].token for entity_id in sorted(request.entity_ids)
    )
    updated_cache = GeometryModelCache(
        cached_models,
        response.sequence,
        response.generation,
    )
    return Ok(
        GeometrySnapshotUpdate(
            cache=updated_cache,
            snapshot=GeometryPlanningSnapshot(
                observation_id=response.observation_id,
                generation=response.generation,
                source_revision=response.source_revision,
                sequence=response.sequence,
                world=world,
                model_tokens=selected_tokens,
                robot_entity_id=robot_entity_id,
                attachments=tuple(
                    sorted(
                        attachments,
                        key=lambda item: item.object_entity_id,
                    )
                ),
            ),
        )
    )


GeometryClient: TypeAlias = GeometryAdapterPort


__all__ = [
    "GeometryAdapterPort",
    "GeometryAttachment",
    "GeometryClient",
    "GeometryEntityModel",
    "GeometryEntityState",
    "GeometryLinkModel",
    "GeometryLinkState",
    "GeometryModelCache",
    "GeometryModelToken",
    "GeometryPlanningSnapshot",
    "GeometryServiceSnapshot",
    "GeometrySnapshotError",
    "GeometrySnapshotErrorCode",
    "GeometrySnapshotRequest",
    "GeometrySnapshotUpdate",
    "build_geometry_snapshot_request",
    "materialize_geometry_snapshot",
]
