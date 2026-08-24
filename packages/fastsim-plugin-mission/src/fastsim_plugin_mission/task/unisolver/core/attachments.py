from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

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


class ArmContextErrorCode(StrEnum):
    INVALID_CONTEXT = "invalid_context"
    ROBOT_MISMATCH = "robot_mismatch"
    FRAME_MISMATCH = "frame_mismatch"
    STALE_REVISION = "stale_revision"
    REVISION_CONFLICT = "revision_conflict"
    UNSUPPORTED_ATTACHMENTS = "unsupported_attachments"


@dataclass(frozen=True, slots=True)
class ArmContextError:
    code: ArmContextErrorCode
    message: str


__all__ = [
    "ArmContextError",
    "ArmContextErrorCode",
    "AttachedObject",
    "RobotAttachmentState",
]
