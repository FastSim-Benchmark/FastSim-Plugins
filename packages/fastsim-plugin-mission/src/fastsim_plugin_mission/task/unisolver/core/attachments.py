from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import StrEnum
from hashlib import sha256
from pathlib import Path

from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionObject
from fastsim_plugin_mission.task.unisolver.core.errors import UnsupportedCapabilityError
from fastsim_plugin_mission.task.unisolver.core.geometry import (
    Capsule,
    Cuboid,
    Cylinder,
    Sphere,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.models import Transform


@dataclass(frozen=True, slots=True)
class AttachedObject:
    """One simulator-observed object rigidly attached to a robot link."""

    object_id: str
    robot_id: str
    robot_link: str
    link_from_object: Transform

    def __post_init__(self) -> None:
        values = {
            "object_id": str(self.object_id).strip(),
            "robot_id": str(self.robot_id).strip(),
            "robot_link": str(self.robot_link).strip(),
        }
        if any(not value for value in values.values()):
            raise ValueError("attachment ids and robot link must be non-empty")
        for name, value in values.items():
            object.__setattr__(self, name, value)
        if not isinstance(self.link_from_object, Transform):
            raise TypeError("link_from_object must be a Transform")


@dataclass(frozen=True, slots=True)
class RobotAttachmentState:
    """Authoritative attachment observation supplied by the Task owner."""

    robot_id: str
    revision: int
    attachments: tuple[AttachedObject, ...] = ()

    def __post_init__(self) -> None:
        robot_id = str(self.robot_id).strip()
        attachments = tuple(self.attachments)
        revision = int(self.revision)
        if not robot_id:
            raise ValueError("attachment state robot_id must be non-empty")
        if revision < 0:
            raise ValueError("attachment state revision must be non-negative")
        if any(not isinstance(item, AttachedObject) for item in attachments):
            raise TypeError("attachments must contain AttachedObject values")
        if any(item.robot_id != robot_id for item in attachments):
            raise ValueError("every attachment must belong to the state robot")
        object_ids = tuple(item.object_id for item in attachments)
        if len(object_ids) != len(set(object_ids)):
            raise ValueError("an object can be attached only once")
        object.__setattr__(self, "robot_id", robot_id)
        object.__setattr__(self, "revision", revision)
        object.__setattr__(self, "attachments", attachments)

    @classmethod
    def empty(cls, robot_id: str, *, revision: int = 0) -> RobotAttachmentState:
        return cls(robot_id=robot_id, revision=revision)


def attached_object_geometry_sha256(
    collision_object: CollisionObject,
    attachment: AttachedObject,
) -> str:
    """Digest the Mission collision facts fitted for one attached payload.

    Captured meshes are identified by the digest-named, already verified
    Mission artifact plus scale and every object/link/collision transform.  An
    arbitrary local path is never accepted as content identity.
    """

    if not isinstance(collision_object, CollisionObject):
        raise TypeError("collision_object must be a CollisionObject")
    if not isinstance(attachment, AttachedObject):
        raise TypeError("attachment must be an AttachedObject")
    if collision_object.object_id != attachment.object_id:
        raise ValueError("attachment and collision object identities differ")
    digest = sha256(b"fastsim-mission-curobo-attached-geometry-v1\0")

    def text_value(value: str) -> None:
        encoded = value.encode("utf-8")
        digest.update(struct.pack(">Q", len(encoded)))
        digest.update(encoded)

    def transform_value(value: Transform) -> None:
        digest.update(struct.pack(">7d", *value.position, *value.quaternion))

    text_value(collision_object.object_id)
    text_value(attachment.robot_link)
    transform_value(attachment.link_from_object)
    for link in sorted(collision_object.links, key=lambda item: item.link_id):
        text_value(link.link_id)
        transform_value(link.object_from_link)
        for collision in sorted(link.collisions, key=lambda item: item.collision_id):
            text_value(collision.collision_id)
            transform_value(collision.local_pose)
            if collision.collision_filter is not None:
                text_value("authored-collision-filter-v1")
                text_value(collision.collision_filter.layer)
                digest.update(struct.pack(">Q", len(collision.collision_filter.collides_with)))
                for layer in collision.collision_filter.collides_with:
                    text_value(layer)
            shape = collision.geometry
            text_value(type(shape).__name__)
            if isinstance(shape, Cuboid):
                digest.update(struct.pack(">3d", *shape.size))
            elif isinstance(shape, Sphere):
                digest.update(struct.pack(">d", shape.radius))
            elif isinstance(shape, Cylinder):
                digest.update(struct.pack(">2d", shape.radius, shape.height))
            elif isinstance(shape, Capsule):
                digest.update(struct.pack(">7d", shape.radius, *shape.base, *shape.tip))
            elif isinstance(shape, TriangleMesh):
                source = Path(shape.file_path).stem
                if len(source) != 64 or any(character not in "0123456789abcdef" for character in source):
                    raise UnsupportedCapabilityError(
                        "attached TriangleMesh must use a digest-named Mission capture artifact"
                    )
                text_value(source)
                digest.update(struct.pack(">4d", *shape.scale, shape.bounding_radius))
            else:
                raise UnsupportedCapabilityError(f"attached geometry {type(shape).__name__} is unsupported")
    return digest.hexdigest()


class ArmContextErrorCode(StrEnum):
    INVALID_CONTEXT = "invalid_context"
    ROBOT_MISMATCH = "robot_mismatch"
    FRAME_MISMATCH = "frame_mismatch"
    STALE_REVISION = "stale_revision"
    REVISION_CONFLICT = "revision_conflict"
    UNSUPPORTED_ATTACHMENTS = "unsupported_attachments"
    ATTACHMENT_SLOT_CAPACITY = "attachment_slot_capacity"
    ATTACHMENT_ANCHOR_MISMATCH = "attachment_anchor_mismatch"
    ATTACHMENT_GEOMETRY_INVALID = "attachment_geometry_invalid"


@dataclass(frozen=True, slots=True)
class ArmContextError:
    code: ArmContextErrorCode
    message: str


__all__ = [
    "ArmContextError",
    "ArmContextErrorCode",
    "AttachedObject",
    "RobotAttachmentState",
    "attached_object_geometry_sha256",
]
