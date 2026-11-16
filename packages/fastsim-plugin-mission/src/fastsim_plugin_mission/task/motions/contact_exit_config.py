"""Explicit contact identity for a planned whole-body Cartesian separation."""

from dataclasses import dataclass, field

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
class ContactExitContact:
    """One exact geometry and its own collision-bearing robot frames."""

    geometry: str
    robot_frames: tuple[str, ...]

    def __post_init__(self) -> None:
        if not isinstance(self.geometry, str) or not self.geometry or self.geometry != self.geometry.strip():
            raise ValueError("contact_exit.geometry must name one exact scene reference")
        frames = self.robot_frames
        if (not isinstance(frames, tuple) or not frames
                or any(not isinstance(frame, str) or not frame or frame != frame.strip() for frame in frames)
                or len(set(frames)) != len(frames)):
            raise ValueError("contact_exit.robot_frames must name distinct exact robot frames")


@dataclass(frozen=True, slots=True)
class ContactExit:
    """Exact geometry/frame selections on one explicitly owned scene object.

    This declaration is not a collision certificate or a collision exclusion.
    The measured start, every planned sample and execution still need the
    unilateral contact checks. The penetration budget is deliberately fixed.
    """

    object: str
    geometry: str
    robot_frames: tuple[str, ...]
    additional_contacts: tuple[ContactExitContact, ...] = field(default=(), kw_only=True)
    max_measured_replans: int = field(default=0, kw_only=True)

    def __post_init__(self) -> None:
        if not isinstance(self.object, str) or not self.object or self.object != self.object.strip():
            raise ValueError("contact_exit.object must name one exact scene reference")
        ContactExitContact(self.geometry, self.robot_frames)
        if type(self.max_measured_replans) is not int or not 0 <= self.max_measured_replans <= 3:
            raise ValueError("contact_exit.max_measured_replans must be an integer from 0 to 3")
        if (not isinstance(self.additional_contacts, tuple)
                or any(not isinstance(item, ContactExitContact) for item in self.additional_contacts)):
            raise ValueError("contact_exit.additional_contacts must contain exact geometry/frame selections")
        geometries = [self.geometry, *(item.geometry for item in self.additional_contacts)]
        if len(set(geometries)) != len(geometries):
            raise ValueError("contact_exit cannot declare duplicate geometries")

    @property
    def contacts(self) -> tuple[ContactExitContact, ...]:
        return (ContactExitContact(self.geometry, self.robot_frames), *self.additional_contacts)


def decode_contact_exit(value: object, path: str) -> ContactExit:
    mapping = as_mapping(value, path)
    keys = {"object", "geometry", "robot_frames"}
    reject_unknown_fields(mapping, keys | {"additional_contacts", "max_measured_replans"}, path)
    require_fields(mapping, keys, path)
    replans = mapping.get("max_measured_replans", 0)
    if type(replans) is not int or not 0 <= replans <= 3:
        raise ValueError("contact_exit.max_measured_replans must be an integer from 0 to 3")
    additional = []
    values = as_sequence(mapping.get("additional_contacts", []), child_path(path, "additional_contacts"))
    for index, raw in enumerate(values):
        entry_path = child_path(path, f"additional_contacts[{index}]")
        entry = as_mapping(raw, entry_path)
        fields = {"geometry", "robot_frames"}
        reject_unknown_fields(entry, fields, entry_path)
        require_fields(entry, fields, entry_path)
        additional.append(ContactExitContact(
            as_non_empty_string(entry["geometry"], child_path(entry_path, "geometry")),
            tuple(as_non_empty_string(frame, child_path(entry_path, "robot_frames"))
                  for frame in as_sequence(entry["robot_frames"], child_path(entry_path, "robot_frames"))),
        ))
    return ContactExit(
        object=as_non_empty_string(mapping["object"], child_path(path, "object")),
        geometry=as_non_empty_string(mapping["geometry"], child_path(path, "geometry")),
        robot_frames=tuple(as_non_empty_string(frame, child_path(path, "robot_frames"))
                           for frame in as_sequence(mapping["robot_frames"], child_path(path, "robot_frames"))),
        additional_contacts=tuple(additional),
        max_measured_replans=replans,
    )


def encode_contact_exit(value: ContactExit) -> dict[str, object]:
    result: dict[str, object] = {
        "object": value.object, "geometry": value.geometry, "robot_frames": list(value.robot_frames),
    }
    if value.additional_contacts:
        result["additional_contacts"] = [
            {"geometry": item.geometry, "robot_frames": list(item.robot_frames)}
            for item in value.additional_contacts
        ]
    if value.max_measured_replans:
        result["max_measured_replans"] = value.max_measured_replans
    return result
