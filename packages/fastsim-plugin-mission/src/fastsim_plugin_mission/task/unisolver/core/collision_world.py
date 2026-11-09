from __future__ import annotations

from collections.abc import Callable, Hashable, Mapping
from dataclasses import dataclass
from enum import StrEnum
from types import MappingProxyType
from typing import TypeVar

from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.geometry import CollisionShape
from fastsim_plugin_mission.task.unisolver.core.models import IDENTITY_TRANSFORM, Pose, Transform
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result

UpdateT = TypeVar("UpdateT")
UpdateKeyT = TypeVar("UpdateKeyT", bound=Hashable)


@dataclass(frozen=True, slots=True)
class CollisionPolicy:
    """Request-scoped exclusions expressed in stable collision-element ids."""

    disabled_collision_ids: frozenset[str] = frozenset()
    stationary_contact_links: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        links = self.stationary_contact_links
        if (not isinstance(links, tuple)
                or any(not isinstance(link, str) or not link or link != link.strip() for link in links)
                or len(set(links)) != len(links)):
            raise ValueError("stationary_contact_links must name distinct exact robot links")
        values = frozenset(str(value).strip() for value in self.disabled_collision_ids)
        if any(not value for value in values):
            raise ValueError("disabled collision ids must be non-empty")
        object.__setattr__(self, "disabled_collision_ids", values)


@dataclass(frozen=True, slots=True)
class CollisionFilter:
    """Captured, bilateral authored collision-layer membership."""

    layer: str
    collides_with: tuple[str, ...]

    def __post_init__(self) -> None:
        if not isinstance(self.layer, str) or not self.layer.strip():
            raise ValueError("collision filter layer must be non-empty")
        values = tuple(self.collides_with)
        if any(not isinstance(value, str) or not value.strip() for value in values):
            raise ValueError("collision filter memberships must be non-empty names")
        object.__setattr__(self, "collides_with", tuple(sorted(set(values))))

    def interacts(self, other: CollisionFilter | None) -> bool:
        return other is None or (
            other.layer in self.collides_with and self.layer in other.collides_with
        )


@dataclass(frozen=True, slots=True)
class CollisionElement:
    """One immutable collision shape fixed in a collision-link frame."""

    collision_id: str
    geometry: CollisionShape
    local_pose: Transform = IDENTITY_TRANSFORM
    collision_filter: CollisionFilter | None = None

    def __post_init__(self) -> None:
        collision_id = str(self.collision_id).strip()
        if not collision_id:
            raise ValueError("collision_id must be non-empty")
        object.__setattr__(self, "collision_id", collision_id)
        if self.collision_filter is not None and not isinstance(self.collision_filter, CollisionFilter):
            raise TypeError("collision_filter must be a CollisionFilter or None")


@dataclass(frozen=True, slots=True)
class CollisionLink:
    """Collision geometry whose articulated pose is resolved upstream."""

    link_id: str
    collisions: tuple[CollisionElement, ...]
    object_from_link: Transform = IDENTITY_TRANSFORM
    revision: int = 0

    def __post_init__(self) -> None:
        link_id = str(self.link_id).strip()
        collisions = tuple(self.collisions)
        revision = int(self.revision)
        if not link_id:
            raise ValueError("collision link_id must be non-empty")
        if revision < 0:
            raise ValueError("collision link revision must be non-negative")
        collision_ids = tuple(item.collision_id for item in collisions)
        if len(collision_ids) != len(set(collision_ids)):
            raise ValueError("collision ids must be unique within a link")
        object.__setattr__(self, "link_id", link_id)
        object.__setattr__(self, "collisions", collisions)
        object.__setattr__(self, "revision", revision)


@dataclass(frozen=True, slots=True)
class CollisionObject:
    """A rigid or articulated collision object in a stable world frame."""

    object_id: str
    pose: Pose
    links: tuple[CollisionLink, ...]
    revision: int = 0

    def __post_init__(self) -> None:
        object_id = str(self.object_id).strip()
        links = tuple(self.links)
        revision = int(self.revision)
        if not object_id:
            raise ValueError("collision object_id must be non-empty")
        if revision < 0:
            raise ValueError("collision object revision must be non-negative")
        link_ids = tuple(link.link_id for link in links)
        if len(link_ids) != len(set(link_ids)):
            raise ValueError("collision link ids must be unique within an object")
        object.__setattr__(self, "object_id", object_id)
        object.__setattr__(self, "links", links)
        object.__setattr__(self, "revision", revision)


@dataclass(frozen=True, slots=True)
class CollisionWorld:
    """Backend-neutral source collision world retained by UniSolver."""

    frame_id: FrameId
    revision: int
    objects: tuple[CollisionObject, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.frame_id, FrameId):
            raise TypeError("collision world frame_id must be a FrameId")
        revision = int(self.revision)
        objects = tuple(self.objects)
        if revision < 0:
            raise ValueError("collision world revision must be non-negative")
        object_ids = tuple(item.object_id for item in objects)
        if len(object_ids) != len(set(object_ids)):
            raise ValueError("collision object ids must be unique")
        if any(item.pose.frame_id != self.frame_id for item in objects):
            raise FrameMismatchError(
                "collision objects and their world must use the same frame"
            )
        collision_ids = tuple(
            collision.collision_id
            for item in objects
            for link in item.links
            for collision in link.collisions
        )
        if len(collision_ids) != len(set(collision_ids)):
            raise ValueError("collision ids must be unique across the world")
        object.__setattr__(self, "revision", revision)
        object.__setattr__(self, "objects", objects)

    @classmethod
    def empty(cls, frame_id: FrameId, *, revision: int = 0) -> CollisionWorld:
        return cls(frame_id=frame_id, revision=revision)


@dataclass(frozen=True, slots=True)
class ObjectPoseUpdate:
    object_id: str
    pose: Pose
    object_revision: int

    def __post_init__(self) -> None:
        object_id = str(self.object_id).strip()
        revision = int(self.object_revision)
        if not object_id:
            raise ValueError("object pose update object_id must be non-empty")
        if revision < 0:
            raise ValueError("object pose update revision must be non-negative")
        object.__setattr__(self, "object_id", object_id)
        object.__setattr__(self, "object_revision", revision)


@dataclass(frozen=True, slots=True)
class LinkPoseUpdate:
    object_id: str
    link_id: str
    object_from_link: Transform
    link_revision: int

    def __post_init__(self) -> None:
        object_id = str(self.object_id).strip()
        link_id = str(self.link_id).strip()
        revision = int(self.link_revision)
        if not object_id or not link_id:
            raise ValueError("link pose update ids must be non-empty")
        if revision < 0:
            raise ValueError("link pose update revision must be non-negative")
        object.__setattr__(self, "object_id", object_id)
        object.__setattr__(self, "link_id", link_id)
        object.__setattr__(self, "link_revision", revision)


@dataclass(frozen=True, slots=True)
class FlattenedCollision:
    """One world-framed collision shape derived from the object hierarchy."""

    collision_id: str
    object_id: str
    link_id: str
    pose: Pose
    geometry: CollisionShape
    collision_filter: CollisionFilter | None = None


class WorldUpdateErrorCode(StrEnum):
    WORLD_NOT_INITIALIZED = "world_not_initialized"
    INVALID_REVISION = "invalid_revision"
    FRAME_MISMATCH = "frame_mismatch"
    STALE_REVISION = "stale_revision"
    REVISION_CONFLICT = "revision_conflict"
    UNKNOWN_OBJECT = "unknown_object"
    UNKNOWN_LINK = "unknown_link"
    DUPLICATE_ID = "duplicate_id"


@dataclass(frozen=True, slots=True)
class WorldUpdateError:
    code: WorldUpdateErrorCode
    message: str
    object_id: str | None = None
    link_id: str | None = None


def flatten_collision_world(world: CollisionWorld) -> tuple[FlattenedCollision, ...]:
    """Resolve object, link and collision-local transforms in the world frame."""

    return tuple(
        FlattenedCollision(
            collision_id=collision.collision_id,
            object_id=item.object_id,
            link_id=link.link_id,
            pose=item.pose.compose(
                link.object_from_link.compose(collision.local_pose)
            ),
            geometry=collision.geometry,
            collision_filter=collision.collision_filter,
        )
        for item in world.objects
        for link in item.links
        for collision in link.collisions
    )


def replace_collision_world(
    current: CollisionWorld | None,
    replacement: CollisionWorld,
) -> Result[CollisionWorld, WorldUpdateError]:
    if current is None or replacement.revision > current.revision:
        return Ok(replacement)
    if replacement.revision < current.revision:
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.STALE_REVISION,
                f"world revision regressed from {current.revision} to "
                f"{replacement.revision}",
            )
        )
    if replacement == current:
        return Ok(current)
    return Err(
        WorldUpdateError(
            WorldUpdateErrorCode.REVISION_CONFLICT,
            f"world revision {replacement.revision} has conflicting contents",
        )
    )


def upsert_collision_objects(
    world: CollisionWorld,
    objects: tuple[CollisionObject, ...],
    *,
    world_revision: int,
) -> Result[CollisionWorld, WorldUpdateError]:
    revision_error = _world_revision_value_error(world_revision)
    if revision_error is not None:
        return Err(revision_error)
    incoming = tuple(objects)
    ids = tuple(item.object_id for item in incoming)
    if len(ids) != len(set(ids)):
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.DUPLICATE_ID,
                "upsert contains duplicate collision object ids",
            )
        )
    if any(item.pose.frame_id != world.frame_id for item in incoming):
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.FRAME_MISMATCH,
                "upserted collision objects must use the world frame",
            )
        )
    current_objects = {item.object_id: item for item in world.objects}
    for item in incoming:
        current = current_objects.get(item.object_id)
        if current is None:
            continue
        object_revision_error = _revision_error(
            current.revision,
            item.revision,
            current,
            item,
            object_id=item.object_id,
        )
        if object_revision_error is not None:
            return Err(object_revision_error)
    replacements = {item.object_id: item for item in incoming}
    candidate_objects = tuple(
        replacements.pop(item.object_id, item) for item in world.objects
    ) + tuple(replacements.values())
    duplicate_collision_id = _first_duplicate_collision_id(candidate_objects)
    if duplicate_collision_id is not None:
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.DUPLICATE_ID,
                f"duplicate collision id {duplicate_collision_id!r}",
            )
        )
    candidate = CollisionWorld(
        frame_id=world.frame_id,
        revision=int(world_revision),
        objects=candidate_objects,
    )
    return _accept_mutation(world, candidate)


def update_object_poses(
    world: CollisionWorld,
    updates: tuple[ObjectPoseUpdate, ...],
    *,
    world_revision: int,
) -> Result[CollisionWorld, WorldUpdateError]:
    revision_error = _world_revision_value_error(world_revision)
    if revision_error is not None:
        return Err(revision_error)
    indexed = _unique_updates(
        tuple(updates),
        lambda item: item.object_id,
        "object pose update",
    )
    if isinstance(indexed, Err):
        return indexed
    objects = {item.object_id: item for item in world.objects}
    for update in indexed.value.values():
        current = objects.get(update.object_id)
        if current is None:
            return Err(
                WorldUpdateError(
                    WorldUpdateErrorCode.UNKNOWN_OBJECT,
                    f"unknown collision object {update.object_id!r}",
                    object_id=update.object_id,
                )
            )
        if update.pose.frame_id != world.frame_id:
            return Err(
                WorldUpdateError(
                    WorldUpdateErrorCode.FRAME_MISMATCH,
                    f"collision object {update.object_id!r} uses another frame",
                    object_id=update.object_id,
                )
            )
        revision_error = _revision_error(
            current.revision,
            update.object_revision,
            current.pose,
            update.pose,
            object_id=update.object_id,
        )
        if revision_error is not None:
            return Err(revision_error)
        objects[update.object_id] = CollisionObject(
            object_id=current.object_id,
            pose=update.pose,
            links=current.links,
            revision=update.object_revision,
        )
    candidate = CollisionWorld(
        world.frame_id,
        int(world_revision),
        tuple(objects[item.object_id] for item in world.objects),
    )
    return _accept_mutation(world, candidate)


def update_link_poses(
    world: CollisionWorld,
    updates: tuple[LinkPoseUpdate, ...],
    *,
    world_revision: int,
) -> Result[CollisionWorld, WorldUpdateError]:
    revision_error = _world_revision_value_error(world_revision)
    if revision_error is not None:
        return Err(revision_error)
    indexed = _unique_updates(
        tuple(updates),
        lambda item: (item.object_id, item.link_id),
        "link pose update",
    )
    if isinstance(indexed, Err):
        return indexed
    objects = {item.object_id: item for item in world.objects}
    grouped: dict[str, dict[str, LinkPoseUpdate]] = {}
    for update in indexed.value.values():
        grouped.setdefault(update.object_id, {})[update.link_id] = update
    for object_id, object_updates in grouped.items():
        current_object = objects.get(object_id)
        if current_object is None:
            return Err(
                WorldUpdateError(
                    WorldUpdateErrorCode.UNKNOWN_OBJECT,
                    f"unknown collision object {object_id!r}",
                    object_id=object_id,
                )
            )
        links = {link.link_id: link for link in current_object.links}
        for link_id, update in object_updates.items():
            current_link = links.get(link_id)
            if current_link is None:
                return Err(
                    WorldUpdateError(
                        WorldUpdateErrorCode.UNKNOWN_LINK,
                        f"unknown collision link {object_id!r}/{link_id!r}",
                        object_id=object_id,
                        link_id=link_id,
                    )
                )
            revision_error = _revision_error(
                current_link.revision,
                update.link_revision,
                current_link.object_from_link,
                update.object_from_link,
                object_id=object_id,
                link_id=link_id,
            )
            if revision_error is not None:
                return Err(revision_error)
            links[link_id] = CollisionLink(
                link_id=current_link.link_id,
                collisions=current_link.collisions,
                object_from_link=update.object_from_link,
                revision=update.link_revision,
            )
        objects[object_id] = CollisionObject(
            object_id=current_object.object_id,
            pose=current_object.pose,
            links=tuple(links[link.link_id] for link in current_object.links),
            revision=current_object.revision,
        )
    candidate = CollisionWorld(
        world.frame_id,
        int(world_revision),
        tuple(objects[item.object_id] for item in world.objects),
    )
    return _accept_mutation(world, candidate)


def remove_collision_objects(
    world: CollisionWorld,
    object_ids: tuple[str, ...],
    *,
    world_revision: int,
) -> Result[CollisionWorld, WorldUpdateError]:
    revision_error = _world_revision_value_error(world_revision)
    if revision_error is not None:
        return Err(revision_error)
    values = tuple(str(value).strip() for value in object_ids)
    if len(values) != len(set(values)):
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.DUPLICATE_ID,
                "remove contains duplicate collision object ids",
            )
        )
    known = {item.object_id for item in world.objects}
    unknown = tuple(value for value in values if value not in known)
    if unknown:
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.UNKNOWN_OBJECT,
                f"unknown collision object {unknown[0]!r}",
                object_id=unknown[0],
            )
        )
    removed = frozenset(values)
    candidate = CollisionWorld(
        world.frame_id,
        int(world_revision),
        tuple(item for item in world.objects if item.object_id not in removed),
    )
    return _accept_mutation(world, candidate)


def _accept_mutation(
    current: CollisionWorld,
    candidate: CollisionWorld,
) -> Result[CollisionWorld, WorldUpdateError]:
    if candidate.revision < current.revision:
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.STALE_REVISION,
                f"world revision regressed from {current.revision} to "
                f"{candidate.revision}",
            )
        )
    if candidate.revision == current.revision:
        if candidate == current:
            return Ok(current)
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.REVISION_CONFLICT,
                f"world revision {candidate.revision} has conflicting contents",
            )
        )
    return Ok(candidate)


def _world_revision_value_error(
    revision: int,
) -> WorldUpdateError | None:
    if int(revision) >= 0:
        return None
    return WorldUpdateError(
        WorldUpdateErrorCode.INVALID_REVISION,
        "world revision must be non-negative",
    )


def _first_duplicate_collision_id(
    objects: tuple[CollisionObject, ...],
) -> str | None:
    seen: set[str] = set()
    for item in objects:
        for link in item.links:
            for collision in link.collisions:
                if collision.collision_id in seen:
                    return collision.collision_id
                seen.add(collision.collision_id)
    return None


def _revision_error(
    current_revision: int,
    incoming_revision: int,
    current_value: object,
    incoming_value: object,
    *,
    object_id: str,
    link_id: str | None = None,
) -> WorldUpdateError | None:
    if incoming_revision < current_revision:
        return WorldUpdateError(
            WorldUpdateErrorCode.STALE_REVISION,
            f"revision regressed from {current_revision} to {incoming_revision}",
            object_id=object_id,
            link_id=link_id,
        )
    if incoming_revision == current_revision and incoming_value != current_value:
        return WorldUpdateError(
            WorldUpdateErrorCode.REVISION_CONFLICT,
            f"revision {incoming_revision} has conflicting contents",
            object_id=object_id,
            link_id=link_id,
        )
    return None


def _unique_updates(
    updates: tuple[UpdateT, ...],
    key: Callable[[UpdateT], UpdateKeyT],
    description: str,
) -> Result[Mapping[UpdateKeyT, UpdateT], WorldUpdateError]:
    keys = tuple(key(item) for item in updates)
    if len(keys) != len(set(keys)):
        return Err(
            WorldUpdateError(
                WorldUpdateErrorCode.DUPLICATE_ID,
                f"{description} contains duplicate ids",
            )
        )
    return Ok(MappingProxyType(dict(zip(keys, updates, strict=False))))


__all__ = [
    "CollisionElement",
    "CollisionLink",
    "CollisionObject",
    "CollisionPolicy",
    "CollisionWorld",
    "FlattenedCollision",
    "LinkPoseUpdate",
    "ObjectPoseUpdate",
    "WorldUpdateError",
    "WorldUpdateErrorCode",
    "flatten_collision_world",
    "remove_collision_objects",
    "replace_collision_world",
    "update_link_poses",
    "update_object_poses",
    "upsert_collision_objects",
]
