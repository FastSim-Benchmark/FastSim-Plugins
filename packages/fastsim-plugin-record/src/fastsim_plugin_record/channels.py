"""Fail-closed projection from locked observation descriptors to FSR streams."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any

from .config import CameraSelection, RecordConfig
from .model import LaneName, StreamSpec
from .streams import (
    OBSERVATION_NUMERIC_STREAM_ID,
    camera_intrinsics_stream,
    camera_quaternion_xyzw_stream,
    camera_rgb_stream,
    camera_translation_stream,
    numeric_observation_stream,
)

_CAMERA_ALIAS = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}\Z")
_SHA256 = frozenset("0123456789abcdef")
_MAX_ITEM_BYTES = 64 << 20
_CALIBRATION_FIELDS = frozenset(
    {
        "calibration_digest",
        "distortion_model",
        "distortion_parameters",
        "far_plane_m",
        "height_px",
        "horizontal_fov_degrees",
        "near_plane_m",
        "optical_frame_convention",
        "pixel_convention",
        "projection_model",
        "width_px",
    }
)
CalibrationProfile = tuple[tuple[str, object], ...]


class ObservationChannelConfigurationError(ValueError):
    pass


@dataclass(frozen=True, slots=True)
class ObservationChannelRoute:
    channel: str
    stream_id: str
    lane: LaneName
    required: bool
    schema: str
    shape: tuple[int, ...]
    dtype: str
    unit: str
    frame: str
    entity_id: str
    camera_name: str | None = None
    camera_role: str | None = None
    initial_calibration_digest: str | None = None
    initial_calibration_profile: CalibrationProfile | None = None


@dataclass(frozen=True, slots=True)
class ObservationCapturePlan:
    routes: Mapping[str, ObservationChannelRoute]
    streams: tuple[StreamSpec, ...]
    encoded_media_channels: frozenset[str] = frozenset()

    @property
    def channels(self) -> frozenset[str]:
        return frozenset(self.routes)

    @property
    def enabled(self) -> bool:
        return bool(self.routes)

    @property
    def observation_channels(self) -> frozenset[str]:
        return self.channels - self.encoded_media_channels

    @property
    def has_media(self) -> bool:
        return any(route.lane is LaneName.MEDIA for route in self.routes.values())

    @property
    def requires_channel_capture(self) -> bool:
        """Whether camera records require independent channel ordering."""

        return any(route.camera_role == "rgb" for route in self.routes.values())


def build_observation_capture_plan(
    config: RecordConfig,
    manifest: Mapping[str, Any],
    *,
    locked_channels: tuple[str, ...] | None = None,
    encoded_media_channels: frozenset[str] = frozenset(),
) -> ObservationCapturePlan:
    descriptors = _observation_descriptors(manifest)
    locked = None if locked_channels is None else _locked_channel_set(locked_channels, descriptors)
    routes: dict[str, ObservationChannelRoute] = {}
    camera_stream_specs: list[StreamSpec] = []
    camera_channels: set[str] = set()

    for camera_name, selection in sorted(config.streams.cameras.items()):
        if _CAMERA_ALIAS.fullmatch(camera_name) is None:
            raise ObservationChannelConfigurationError(
                f"camera selection name {camera_name!r} is not a portable FSR alias"
            )
        if selection.every_n_samples != 1:
            raise ObservationChannelConfigurationError(
                f"camera selection {camera_name!r} every_n_samples must be 1; "
                "capture cadence is locked by runtime.sensor_hz before global sequence allocation"
            )
        camera_routes, camera_specs = _camera_capture(
            camera_name,
            selection,
            descriptors,
            preencoded_rgb=selection.rgb in encoded_media_channels,
        )
        for route in camera_routes:
            if route.channel in routes:
                raise ObservationChannelConfigurationError(
                    f"observation channel {route.channel!r} is selected by more than one camera"
                )
            routes[route.channel] = route
            camera_channels.add(route.channel)
        camera_stream_specs.extend(camera_specs)

    numeric = _selected_numeric_channels(config, descriptors, locked_channels=locked)
    for channel, required in sorted(numeric.items()):
        if channel in camera_channels:
            continue
        descriptor = descriptors[channel]
        route = _numeric_route(channel, descriptor, required=required)
        if route.channel in routes:
            raise ObservationChannelConfigurationError(
                f"observation channel {route.channel!r} is selected more than once"
            )
        routes[route.channel] = route

    if not routes:
        if locked:
            raise ObservationChannelConfigurationError("locked observation demand produced no Record routes")
        return ObservationCapturePlan(MappingProxyType({}), (), frozenset())
    if locked is not None and frozenset(routes) != locked:
        raise ObservationChannelConfigurationError("Record routes differ from locked observation demand")
    required_numeric_container = any(route.required for route in routes.values())
    result_streams = [numeric_observation_stream(required=required_numeric_container), *camera_stream_specs]
    if not encoded_media_channels.issubset(camera_channels):
        unknown = sorted(encoded_media_channels - camera_channels)
        raise ObservationChannelConfigurationError(
            f"encoded media channels are not selected camera RGB channels: {unknown!r}"
        )
    return ObservationCapturePlan(MappingProxyType(routes), tuple(result_streams), encoded_media_channels)


def _camera_capture(
    camera_name: str,
    selection: CameraSelection,
    descriptors: Mapping[str, Mapping[str, Any]],
    *,
    preencoded_rgb: bool,
) -> tuple[tuple[ObservationChannelRoute, ...], tuple[StreamSpec, ...]]:
    selected = {
        "rgb": selection.rgb,
        "intrinsics": selection.intrinsics,
        "translation": selection.translation,
        "quaternion_xyzw": selection.quaternion_xyzw,
    }
    if len(set(selected.values())) != 4:
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} must reference four distinct channels"
        )
    descriptor_by_role: dict[str, Mapping[str, Any]] = {}
    for role, channel in selected.items():
        try:
            descriptor_by_role[role] = descriptors[channel]
        except KeyError as error:
            raise ObservationChannelConfigurationError(
                f"camera selection {camera_name!r} references unknown channel {channel!r}"
            ) from error

    expected = {
        "rgb": ("sensor.camera.rgb@1", "uint8", None, "pixel", "sensor"),
        "intrinsics": ("sensor.camera.intrinsics@1", "float64", (3, 3), "pixel", "sensor"),
        "translation": ("sensor.camera.extrinsics-translation@1", "float64", (3,), "m", "world"),
        "quaternion_xyzw": (
            "sensor.camera.extrinsics-quaternion-xyzw@1",
            "float64",
            (4,),
            "dimensionless",
            "world",
        ),
    }
    entities: set[str] = set()
    calibrations: list[Mapping[str, Any]] = []
    shapes: dict[str, tuple[int, ...]] = {}
    for role, descriptor in descriptor_by_role.items():
        schema, dtype, fixed_shape, unit, frame = expected[role]
        shape = _shape(descriptor, f"camera {camera_name!r} {role}")
        if fixed_shape is None:
            if len(shape) != 3 or shape[0] < 1 or shape[1] < 1 or shape[2] != 3:
                raise ObservationChannelConfigurationError(
                    f"camera {camera_name!r} RGB descriptor shape must be [height,width,3]"
                )
        elif shape != fixed_shape:
            raise ObservationChannelConfigurationError(
                f"camera {camera_name!r} {role} descriptor shape must be {fixed_shape!r}"
            )
        _exact_descriptor_value(descriptor, "schema", schema, camera_name, role)
        _exact_descriptor_value(descriptor, "dtype", dtype, camera_name, role)
        _exact_descriptor_value(descriptor, "unit", unit, camera_name, role)
        _exact_descriptor_value(descriptor, "frame", frame, camera_name, role)
        entity_id = descriptor.get("entity_id")
        if type(entity_id) is not str or not entity_id:
            raise ObservationChannelConfigurationError(
                f"camera {camera_name!r} {role} descriptor has no exact entity_id"
            )
        entities.add(entity_id)
        calibration = _calibration(descriptor, camera_name=camera_name, role=role)
        calibrations.append(calibration)
        shapes[role] = shape
    if len(entities) != 1:
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} channels do not belong to one entity"
        )
    digests = {str(value["calibration_digest"]) for value in calibrations}
    if len(digests) != 1:
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} descriptors disagree on calibration_digest"
        )
    calibration_profiles = [calibration_profile(value) for value in calibrations]
    if any(value != calibration_profiles[0] for value in calibration_profiles[1:]):
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} descriptors disagree on calibration fields"
        )
    calibration = calibrations[0]
    rgb_shape = shapes["rgb"]
    if calibration["height_px"] != rgb_shape[0] or calibration["width_px"] != rgb_shape[1]:
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} calibration dimensions differ from RGB shape"
        )
    if _shape_bytes(rgb_shape, "uint8") > _MAX_ITEM_BYTES:
        raise ObservationChannelConfigurationError(
            f"camera selection {camera_name!r} RGB payload exceeds {_MAX_ITEM_BYTES} bytes"
        )

    streams = (
        camera_rgb_stream(
            camera_name,
            channel=selection.rgb,
            shape=(rgb_shape[0], rgb_shape[1], rgb_shape[2]),
            required=selection.required,
            calibration=calibration,
            codec=selection.encoding,
            quality=selection.quality,
            preencoded=preencoded_rgb,
        ),
        camera_intrinsics_stream(
            camera_name,
            channel=selection.intrinsics,
            required=selection.required,
            calibration=calibration,
        ),
        camera_translation_stream(
            camera_name,
            channel=selection.translation,
            required=selection.required,
            calibration=calibration,
        ),
        camera_quaternion_xyzw_stream(
            camera_name,
            channel=selection.quaternion_xyzw,
            required=selection.required,
            calibration=calibration,
        ),
    )
    stream_by_role = dict(zip(selected, streams, strict=True))
    routes = tuple(
        ObservationChannelRoute(
            channel=selected[role],
            stream_id=stream_by_role[role].stream_id,
            lane=stream_by_role[role].lane,
            required=selection.required,
            schema=str(expected[role][0]),
            shape=shapes[role],
            dtype=str(expected[role][1]),
            unit=str(expected[role][3]),
            frame=str(expected[role][4]),
            entity_id=next(iter(entities)),
            camera_name=camera_name,
            camera_role=role,
            initial_calibration_digest=str(calibration["calibration_digest"]),
            initial_calibration_profile=calibration_profile(calibration),
        )
        for role in ("rgb", "intrinsics", "translation", "quaternion_xyzw")
    )
    return routes, streams


def _selected_numeric_channels(
    config: RecordConfig,
    descriptors: Mapping[str, Mapping[str, Any]],
    *,
    locked_channels: frozenset[str] | None,
) -> dict[str, bool]:
    if config.streams.observation_mode == "none":
        return {}
    if config.streams.observation_mode == "explicit":
        selected: dict[str, bool] = {}
        for name, selection in sorted(config.streams.observations.items()):
            if selection.every_n_samples != 1:
                raise ObservationChannelConfigurationError(
                    f"observation selection {name!r} every_n_samples must be 1; "
                    "capture cadence is locked by runtime.sensor_hz before global sequence allocation"
                )
            if selection.channel not in descriptors:
                raise ObservationChannelConfigurationError(
                    f"observation selection {name!r} references unknown channel {selection.channel!r}"
                )
            if selection.channel in selected:
                raise ObservationChannelConfigurationError(
                    f"observation channel {selection.channel!r} is selected more than once"
                )
            selected[selection.channel] = selection.required
        return selected
    selected = {channel: True for channel, descriptor in descriptors.items() if not _is_media_descriptor(descriptor)}
    if locked_channels is not None:
        selected = {channel: required for channel, required in selected.items() if channel in locked_channels}
    return selected


def _numeric_route(
    channel: str,
    descriptor: Mapping[str, Any],
    *,
    required: bool,
) -> ObservationChannelRoute:
    if _is_media_descriptor(descriptor):
        raise ObservationChannelConfigurationError(
            f"media observation {channel!r} must be selected through streams.cameras"
        )
    schema = descriptor.get("schema")
    dtype = descriptor.get("dtype")
    unit = descriptor.get("unit")
    frame = descriptor.get("frame")
    entity_id = descriptor.get("entity_id")
    if (
        type(schema) is not str
        or type(dtype) is not str
        or type(unit) is not str
        or type(frame) is not str
        or type(entity_id) is not str
        or not entity_id
    ):
        raise ObservationChannelConfigurationError(
            f"numeric observation {channel!r} descriptor lacks schema/dtype/unit/frame/entity_id"
        )
    shape = _shape(descriptor, f"numeric observation {channel!r}")
    _numeric_payload_bound(channel, shape, dtype)
    return ObservationChannelRoute(
        channel=channel,
        stream_id=OBSERVATION_NUMERIC_STREAM_ID,
        lane=LaneName.NUMERIC,
        required=required,
        schema=schema,
        shape=shape,
        dtype=dtype,
        unit=unit,
        frame=frame,
        entity_id=entity_id,
    )


def _locked_channel_set(
    channels: tuple[str, ...],
    descriptors: Mapping[str, Mapping[str, Any]],
) -> frozenset[str]:
    if any(type(channel) is not str or not channel for channel in channels) or len(channels) != len(set(channels)):
        raise ObservationChannelConfigurationError("locked observation demand must contain unique channel strings")
    unknown = frozenset(channels) - frozenset(descriptors)
    if unknown:
        raise ObservationChannelConfigurationError(
            f"locked observation demand references unknown channels {sorted(unknown)!r}"
        )
    return frozenset(channels)


def _numeric_payload_bound(channel: str, shape: tuple[int, ...], dtype: str) -> None:
    try:
        import numpy as np

        item_size = int(np.dtype(dtype).itemsize)
    except (ImportError, TypeError, ValueError) as error:
        raise ObservationChannelConfigurationError(
            f"numeric observation {channel!r} has an unsupported dtype {dtype!r}"
        ) from error
    raw_bytes = item_size
    for dimension in shape:
        if raw_bytes > _MAX_ITEM_BYTES // dimension:
            raise ObservationChannelConfigurationError(
                f"numeric observation {channel!r} exceeds the 64 MiB Record item cap"
            )
        raw_bytes *= dimension
    encoded_bound = 6144 + ((raw_bytes + 2) // 3) * 4
    if encoded_bound > _MAX_ITEM_BYTES:
        raise ObservationChannelConfigurationError(
            f"numeric observation {channel!r} JSON encoding exceeds the 64 MiB Record item cap"
        )


def _observation_descriptors(manifest: Mapping[str, Any]) -> Mapping[str, Mapping[str, Any]]:
    raw = manifest.get("observations", ())
    if not isinstance(raw, tuple | list):
        raise ObservationChannelConfigurationError("Run manifest observations must be a sequence")
    result: dict[str, Mapping[str, Any]] = {}
    for value in raw:
        if not isinstance(value, Mapping):
            raise ObservationChannelConfigurationError("Run manifest observation descriptor must be a mapping")
        key = value.get("key")
        if type(key) is not str or not key:
            raise ObservationChannelConfigurationError("Run manifest observation descriptor has no exact key")
        if key in result:
            raise ObservationChannelConfigurationError(f"Run manifest repeats observation channel {key!r}")
        result[key] = value
    return MappingProxyType(result)


def _shape(descriptor: Mapping[str, Any], label: str) -> tuple[int, ...]:
    raw = descriptor.get("shape")
    if not isinstance(raw, tuple | list) or not raw:
        raise ObservationChannelConfigurationError(f"{label} descriptor shape must be a non-empty sequence")
    result = tuple(raw)
    if any(type(size) is not int or size < 1 for size in result):
        raise ObservationChannelConfigurationError(f"{label} descriptor shape must contain positive integers")
    return result


def _exact_descriptor_value(
    descriptor: Mapping[str, Any],
    field: str,
    expected: object,
    camera_name: str,
    role: str,
) -> None:
    if descriptor.get(field) != expected:
        raise ObservationChannelConfigurationError(
            f"camera {camera_name!r} {role} descriptor {field} must be {expected!r}"
        )


def _calibration(
    descriptor: Mapping[str, Any],
    *,
    camera_name: str,
    role: str,
) -> Mapping[str, Any]:
    value = descriptor.get("provenance")
    if not isinstance(value, Mapping) or not _CALIBRATION_FIELDS.issubset(value):
        raise ObservationChannelConfigurationError(
            f"camera {camera_name!r} {role} descriptor has an incomplete calibration provenance"
        )
    digest = value.get("calibration_digest")
    if type(digest) is not str or len(digest) != 64 or any(character not in _SHA256 for character in digest):
        raise ObservationChannelConfigurationError(
            f"camera {camera_name!r} {role} calibration_digest must be lowercase SHA-256"
        )
    for field in ("width_px", "height_px"):
        number = value.get(field)
        if type(number) is not int or number < 1:
            raise ObservationChannelConfigurationError(f"camera calibration {field} must be positive")
    for field in ("near_plane_m", "far_plane_m", "horizontal_fov_degrees"):
        number = value.get(field)
        if not isinstance(number, int | float) or isinstance(number, bool) or not math.isfinite(float(number)):
            raise ObservationChannelConfigurationError(f"camera calibration {field} must be finite")
    if not 0.0 < float(value["near_plane_m"]) < float(value["far_plane_m"]):
        raise ObservationChannelConfigurationError("camera calibration near/far planes are invalid")
    if not 0.0 < float(value["horizontal_fov_degrees"]) < 180.0:
        raise ObservationChannelConfigurationError("camera horizontal_fov_degrees must be in (0,180)")
    _validate_projection_calibration(value)
    return MappingProxyType(dict(value))


def _validate_projection_calibration(value: Mapping[str, Any]) -> None:
    for field, required in (("pixel_convention", "center"), ("optical_frame_convention", "opencv")):
        if value.get(field) != required:
            raise ObservationChannelConfigurationError(f"camera calibration {field} must be {required!r}")
    projection = value.get("projection_model")
    distortion = value.get("distortion_parameters")
    if projection == "pinhole":
        if value.get("distortion_model") != "none" or distortion not in ((), []):
            raise ObservationChannelConfigurationError("pinhole calibration requires none/empty distortion_parameters")
    elif projection == "opencv_pinhole":
        if value.get("distortion_model") != "rational8":
            raise ObservationChannelConfigurationError("opencv_pinhole calibration requires rational8 distortion_model")
        _finite_calibration_vector(distortion, 8, "distortion_parameters")
        if "intrinsics" not in value:
            raise ObservationChannelConfigurationError("opencv_pinhole calibration requires full intrinsics")
    else:
        raise ObservationChannelConfigurationError("camera calibration projection_model is unsupported")
    if "intrinsics" in value:
        intrinsics = _finite_calibration_vector(value["intrinsics"], 9, "intrinsics")
        if (
            intrinsics[0] <= 0.0
            or intrinsics[4] <= 0.0
            or intrinsics[1] != 0.0
            or intrinsics[3] != 0.0
            or intrinsics[6:] != (0.0, 0.0, 1.0)
        ):
            raise ObservationChannelConfigurationError(
                "camera calibration intrinsics must have positive focal lengths, zero skew and [0,0,1] last row"
            )


def _finite_calibration_vector(value: object, size: int, field: str) -> tuple[float, ...]:
    if (
        not isinstance(value, tuple | list)
        or len(value) != size
        or any(
            isinstance(item, bool) or not isinstance(item, int | float) or not math.isfinite(float(item))
            for item in value
        )
    ):
        raise ObservationChannelConfigurationError(f"camera calibration {field} must contain {size} finite numbers")
    return tuple(float(item) for item in value)


def calibration_profile(calibration: Mapping[str, Any]) -> CalibrationProfile:
    """Return the immutable portable camera-calibration fact set."""

    if not _CALIBRATION_FIELDS.issubset(calibration):
        raise ObservationChannelConfigurationError("camera calibration provenance is incomplete")
    _validate_projection_calibration(calibration)
    fields = _CALIBRATION_FIELDS | ({"intrinsics"} if "intrinsics" in calibration else set())
    return tuple((field, _freeze_calibration_value(calibration[field])) for field in sorted(fields))


def _freeze_calibration_value(value: object) -> object:
    if isinstance(value, Mapping):
        return tuple(
            (str(key), _freeze_calibration_value(item))
            for key, item in sorted(value.items(), key=lambda pair: str(pair[0]))
        )
    if isinstance(value, tuple | list):
        return tuple(_freeze_calibration_value(item) for item in value)
    return value


def _is_media_descriptor(descriptor: Mapping[str, Any]) -> bool:
    if descriptor.get("media") is True or type(descriptor.get("media_type")) is str:
        return True
    provenance = descriptor.get("provenance")
    if isinstance(provenance, Mapping) and provenance.get("media") is True:
        return True
    schema = descriptor.get("schema")
    return type(schema) is str and any(
        marker in schema.casefold()
        for marker in ("camera.rgb", "camera.depth", "camera.normals", "segmentation", "image")
    )


def _shape_bytes(shape: tuple[int, ...], dtype: str) -> int:
    size = {"uint8": 1, "float64": 8}.get(dtype)
    if size is None:
        raise ObservationChannelConfigurationError(f"unsupported observation dtype {dtype!r}")
    result = size
    for dimension in shape:
        if result > _MAX_ITEM_BYTES // dimension:
            return _MAX_ITEM_BYTES + 1
        result *= dimension
    return result


__all__ = (
    "ObservationCapturePlan",
    "ObservationChannelConfigurationError",
    "ObservationChannelRoute",
    "build_observation_capture_plan",
)
