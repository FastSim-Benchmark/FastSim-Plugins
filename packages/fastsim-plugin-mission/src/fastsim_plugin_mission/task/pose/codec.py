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
from fastsim_plugin_mission.task.pose.models import (
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
    PoseTrans,
)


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


def _decode_trans(value: object, path: str) -> PoseTrans:
    mapping = as_mapping(value, path)
    common = {"name"}
    inline = {"position", "quaternion"}
    lookup = {"from_object", "to_link"}
    sampled = {"position", "rotation_axis", "samples"}
    fields = set(mapping)
    if fields == common | inline:
        position = cast(
            tuple[float, float, float],
            _decode_vector(mapping["position"], 3, child_path(path, "position")),
        )
        quaternion = cast(
            tuple[float, float, float, float],
            _decode_vector(mapping["quaternion"], 4, child_path(path, "quaternion")),
        )
        from_object = None
        to_link = None
        rotation_axis = None
        samples = None
    elif fields == common | lookup:
        position = None
        quaternion = None
        from_object = as_non_empty_string(
            mapping["from_object"], child_path(path, "from_object")
        )
        to_link = as_non_empty_string(mapping["to_link"], child_path(path, "to_link"))
        rotation_axis = None
        samples = None
    elif fields == common | sampled:
        position = cast(
            tuple[float, float, float],
            _decode_vector(mapping["position"], 3, child_path(path, "position")),
        )
        quaternion = None
        from_object = None
        to_link = None
        rotation_axis = as_non_empty_string(
            mapping["rotation_axis"], child_path(path, "rotation_axis")
        )
        sample_value = mapping["samples"]
        if type(sample_value) is not int:
            raise ConfigurationError(child_path(path, "samples"), "must be an integer")
        samples = sample_value
    else:
        reject_unknown_fields(mapping, common | inline | lookup | sampled, path)
        require_fields(mapping, common, path)
        raise ConfigurationError(
            path,
            "must contain name with exactly one constant, object/link lookup, or sampled relation",
        )
    try:
        return PoseTrans(
            name=as_non_empty_string(mapping["name"], child_path(path, "name")),
            position=position,
            quaternion=quaternion,
            from_object=from_object,
            to_link=to_link,
            rotation_axis=rotation_axis,
            samples=samples,
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def decode_target(value: object, path: str) -> PoseTarget:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"name", "pose", "trans", "world_offset_m"}, path)
    require_fields(mapping, {"name", "pose", "trans"}, path)
    trans_values = as_sequence(mapping["trans"], child_path(path, "trans"))
    transforms = tuple(
        _decode_trans(item, child_path(child_path(path, "trans"), index))
        for index, item in enumerate(trans_values)
    )
    try:
        return PoseTarget(
            name=as_non_empty_string(mapping["name"], child_path(path, "name")),
            pose=decode_pose(mapping["pose"], child_path(path, "pose")),
            trans=transforms,
            world_offset_m=cast(tuple[float, float, float], _decode_vector(
                mapping["world_offset_m"], 3, child_path(path, "world_offset_m")
            )) if "world_offset_m" in mapping else (0.0, 0.0, 0.0),
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def encode_target(target: PoseTarget) -> dict[str, object]:
    transforms: list[dict[str, object]] = []
    for item in target.trans:
        encoded: dict[str, object] = {"name": item.name}
        if item.from_object is not None:
            assert item.to_link is not None
            encoded["from_object"] = item.from_object
            encoded["to_link"] = item.to_link
        elif item.rotation_axis is not None:
            assert item.position is not None and item.samples is not None
            encoded["position"] = list(item.position)
            encoded["rotation_axis"] = item.rotation_axis
            encoded["samples"] = item.samples
        else:
            assert item.position is not None and item.quaternion is not None
            encoded["position"] = list(item.position)
            encoded["quaternion"] = list(item.quaternion)
        transforms.append(encoded)
    result: dict[str, object] = {
        "name": target.name,
        "pose": encode_pose(target.pose),
        "trans": transforms,
    }
    if any(target.world_offset_m):
        result["world_offset_m"] = list(target.world_offset_m)
    return result
