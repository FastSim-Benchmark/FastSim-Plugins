"""Strict decoding for authored pose sources."""

from __future__ import annotations

from typing import cast

from fastsim_plugin_mission.task.config._validation import (
    as_enum,
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.pose.models import PoseConfig, PoseEntry, PoseFrame, PoseSource


def _decode_vector(value: object, size: int, path: str) -> tuple[float, ...]:
    items = as_sequence(value, path)
    if len(items) != size:
        raise ConfigurationError(path, f"expected exactly {size} numbers")
    return tuple(
        as_finite_float(item, child_path(path, index))
        for index, item in enumerate(items)
    )


def decode_pose_entry(value: object, path: str) -> PoseEntry:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"name", "position", "quaternion"}, path)
    require_fields(mapping, {"name", "position", "quaternion"}, path)
    try:
        return PoseEntry(
            name=as_non_empty_string(mapping["name"], child_path(path, "name")),
            position=cast(
                tuple[float, float, float],
                _decode_vector(mapping["position"], 3, child_path(path, "position")),
            ),
            quaternion=cast(
                tuple[float, float, float, float],
                _decode_vector(
                    mapping["quaternion"], 4, child_path(path, "quaternion")
                ),
            ),
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def decode_pose(value: object, path: str) -> PoseConfig:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"source", "frame", "data", "object", "link"}, path)
    require_fields(mapping, {"source", "frame", "data"}, path)
    source = as_enum(mapping["source"], PoseSource, child_path(path, "source"))
    frame = as_enum(mapping["frame"], PoseFrame, child_path(path, "frame"))

    if source is PoseSource.INLINE:
        entries_value = as_sequence(mapping["data"], child_path(path, "data"))
        entries = tuple(
            decode_pose_entry(
                entry,
                child_path(child_path(path, "data"), index),
            )
            for index, entry in enumerate(entries_value)
        )
        data: tuple[PoseEntry, ...] | str = entries
    else:
        data = as_non_empty_string(mapping["data"], child_path(path, "data"))

    object_name = None
    if "object" in mapping:
        object_name = as_non_empty_string(mapping["object"], child_path(path, "object"))
    link = None
    if "link" in mapping:
        link = as_non_empty_string(mapping["link"], child_path(path, "link"))

    try:
        return PoseConfig(
            source=source,
            frame=frame,
            data=data,
            object=object_name,
            link=link,
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def encode_pose(pose: PoseConfig) -> dict[str, object]:
    if pose.source is PoseSource.INLINE:
        assert isinstance(pose.data, tuple)
        data: object = [
            {
                "name": entry.name,
                "position": list(entry.position),
                "quaternion": list(entry.quaternion),
            }
            for entry in pose.data
        ]
    else:
        data = pose.data
    result: dict[str, object] = {
        "source": pose.source.value,
        "frame": pose.frame.value,
        "data": data,
    }
    if pose.object is not None:
        result["object"] = pose.object
    if pose.link is not None:
        result["link"] = pose.link
    return result
