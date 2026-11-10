"""Deterministic authentication of one solver world and attachment basis."""

from __future__ import annotations

from hashlib import sha256

from fastsim_plugin_mission.task.unisolver import (
    Capsule,
    CollisionWorld,
    Cuboid,
    Cylinder,
    RobotAttachmentState,
    Sphere,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.core.geometry import CollisionShape


def _float_text(value: float) -> str:
    return float(value).hex()


def _transform_parts(value: Transform) -> tuple[str, ...]:
    return tuple(
        _float_text(component)
        for component in (*value.position, *value.quaternion)
    )


def _shape_parts(value: CollisionShape) -> tuple[str, ...]:
    if isinstance(value, Cuboid):
        return ("cuboid", *(_float_text(item) for item in value.size))
    if isinstance(value, Sphere):
        return ("sphere", _float_text(value.radius))
    if isinstance(value, Cylinder):
        return (
            "cylinder",
            _float_text(value.radius),
            _float_text(value.height),
        )
    if isinstance(value, Capsule):
        return (
            "capsule",
            _float_text(value.radius),
            *(_float_text(item) for item in value.base),
            *(_float_text(item) for item in value.tip),
        )
    return (
        "triangle_mesh",
        str(value.file_path),
        *(_float_text(item) for item in value.scale),
        _float_text(value.bounding_radius),
    )


def collision_world_digest(value: CollisionWorld) -> str:
    """Hash every collision fact independently of tuple insertion order."""

    parts: list[str] = [value.frame_id.value, str(value.revision)]
    for collision_object in sorted(value.objects, key=lambda item: item.object_id):
        parts.extend(
            (
                "object",
                collision_object.object_id,
                str(collision_object.revision),
                *_transform_parts(collision_object.pose.transform),
            )
        )
        for link in sorted(collision_object.links, key=lambda item: item.link_id):
            parts.extend(
                (
                    "link",
                    link.link_id,
                    str(link.revision),
                    *_transform_parts(link.object_from_link),
                )
            )
            for collision in sorted(
                link.collisions,
                key=lambda item: item.collision_id,
            ):
                parts.extend(
                    (
                        "collision",
                        collision.collision_id,
                        *_shape_parts(collision.geometry),
                        *_transform_parts(collision.local_pose),
                    )
                )
                if collision.collision_filter is not None:
                    parts.extend((
                        "authored-collision-filter-v1",
                        collision.collision_filter.layer,
                        str(len(collision.collision_filter.collides_with)),
                        *collision.collision_filter.collides_with,
                    ))
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


def attachment_state_digest(value: RobotAttachmentState) -> str:
    """Hash the complete authoritative attachment set."""

    parts: list[str] = [value.robot_id, str(value.revision)]
    for attachment in sorted(value.attachments, key=lambda item: item.object_id):
        parts.extend(
            (
                attachment.object_id,
                attachment.robot_id,
                attachment.robot_link,
                *_transform_parts(attachment.link_from_object),
            )
        )
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


def planning_environment_digest(
    sequence: int,
    world: CollisionWorld,
    attachments: RobotAttachmentState,
) -> str:
    """Bind the solver sequence to exact world and attachment contents."""

    parts = (
        str(sequence),
        collision_world_digest(world),
        attachment_state_digest(attachments),
    )
    return sha256("\x1f".join(parts).encode("utf-8")).hexdigest()


__all__ = [
    "attachment_state_digest",
    "collision_world_digest",
    "planning_environment_digest",
]
