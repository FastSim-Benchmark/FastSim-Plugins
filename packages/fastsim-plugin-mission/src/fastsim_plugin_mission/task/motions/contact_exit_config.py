"""Explicit contact identity for a planned whole-body Cartesian separation."""

from dataclasses import dataclass

from fastsim_plugin_mission.task.config._validation import (
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
)

MAX_CONTACT_PENETRATION_M = 0.002
MAX_EXIT_DISTANCE_M = 0.1


@dataclass(frozen=True, slots=True)
class ContactExit:
    """One exact obstacle geometry and the robot frames allowed to leave it.

    This declaration is not a collision certificate or a collision exclusion.
    The measured start, every planned sample and execution still need the
    unilateral contact checks. The penetration budget is deliberately fixed.
    """

    object: str
    geometry: str
    robot_frames: tuple[str, ...]

    def __post_init__(self) -> None:
        for label, value in (("object", self.object), ("geometry", self.geometry)):
            if not isinstance(value, str) or not value or value != value.strip():
                raise ValueError(f"contact_exit.{label} must name one exact scene reference")
        frames = self.robot_frames
        if (not isinstance(frames, tuple) or not frames
                or any(not isinstance(frame, str) or not frame or frame != frame.strip() for frame in frames)
                or len(set(frames)) != len(frames)):
            raise ValueError("contact_exit.robot_frames must name distinct exact robot frames")


def decode_contact_exit(value: object, path: str) -> ContactExit:
    mapping = as_mapping(value, path)
    keys = {"object", "geometry", "robot_frames"}
    reject_unknown_fields(mapping, keys, path)
    require_fields(mapping, keys, path)
    return ContactExit(
        object=as_non_empty_string(mapping["object"], child_path(path, "object")),
        geometry=as_non_empty_string(mapping["geometry"], child_path(path, "geometry")),
        robot_frames=tuple(as_non_empty_string(frame, child_path(path, "robot_frames"))
                           for frame in as_sequence(mapping["robot_frames"], child_path(path, "robot_frames"))),
    )


def encode_contact_exit(value: ContactExit) -> dict[str, object]:
    return {"object": value.object, "geometry": value.geometry, "robot_frames": list(value.robot_frames)}
