"""Stable FSR stream identities and codecs shared with Replay."""

from __future__ import annotations

from collections.abc import Mapping
from types import MappingProxyType
from typing import Any

from fastsim_recording_format import encode_render_state_payload

from .codecs import Float64LEEncoder, RGBImageEncoder, encode_portable_json
from .model import LaneName, StreamSpec

CONTROL_AUTHORED_STREAM_ID = "control.authored"
CONTROL_AUTHORED_SCHEMA_ID = "fastsim-control/1"
CONTROL_AUTHORED_MEDIA_TYPE = "application/vnd.fastsim.control+json"
CONTROL_AUTHORED_PAYLOAD_CODEC = "fastsim-control-json-v1"

CONTROL_APPLIED_STREAM_ID = "control.applied"
CONTROL_APPLIED_SCHEMA_ID = "fastsim-applied-control-frame/1"
CONTROL_APPLIED_MEDIA_TYPE = "application/vnd.fastsim.applied-control-frame+json"
CONTROL_APPLIED_PAYLOAD_CODEC = "fastsim-applied-control-frame-json-v1"

LIFECYCLE_STREAM_ID = "run.lifecycle"
PLUGIN_EVENT_STREAM_ID = "plugin.events"
OBSERVATION_NUMERIC_STREAM_ID = "observations.numeric"
CONTROL_SUBMITTED_STREAM_ID = "control.submitted"
CONTROL_REJECTED_STREAM_ID = "control.rejected"
CONTROL_EVENT_STREAM_ID = "control.events"
CONTROL_RESULT_STREAM_ID = "control.results"
FLUID_EMISSION_STREAM_ID = "fluid.emissions"
FLUID_EMISSION_SCHEMA_ID = "fastsim-fluid-emission-batch/1"
FLUID_EMISSION_MEDIA_TYPE = "application/vnd.fastsim.fluid-emission-batch+json"
FLUID_EMISSION_PAYLOAD_CODEC = "fastsim-portable-json-v1"

RENDER_STATE_STREAM_ID = "render.state"
RENDER_STATE_SCHEMA_ID = "fastsim-render-state-frame/3"
RENDER_STATE_MEDIA_TYPE = "application/vnd.fastsim.render-state"
RENDER_STATE_PAYLOAD_CODEC = "fastsim-render-state-zlib-f32-v3"
RENDER_STATE_KIND = "render.state"
RENDER_STATE_CADENCE_STREAM_ID = "render.state.cadence"
RENDER_STATE_CADENCE_SCHEMA_ID = "fastsim-render-state-cadence/1"

CAMERA_RGB_SCHEMA_ID = "sensor.camera.rgb/1"
CAMERA_INTRINSICS_SCHEMA_ID = "sensor.camera.intrinsics/1"
CAMERA_TRANSLATION_SCHEMA_ID = "sensor.camera.extrinsics-translation/1"
CAMERA_QUATERNION_XYZW_SCHEMA_ID = "sensor.camera.extrinsics-quaternion-xyzw/1"
JPEG_RGB_PAYLOAD_CODEC = "jpeg-rgb24-srgb"
PNG_RGB_PAYLOAD_CODEC = "png-rgb24-srgb"
_MAX_FSR_PAYLOAD_BYTES = 64 << 20


def _encode_chunk(value: object) -> bytes:
    from fastsim.control import encode_chunk

    return encode_chunk(value)  # type: ignore[arg-type]


def _encode_applied_frame(value: object) -> bytes:
    from fastsim.control import encode_applied_frame

    return encode_applied_frame(value)  # type: ignore[arg-type]


def control_authored_stream() -> StreamSpec:
    return StreamSpec(
        stream_id=CONTROL_AUTHORED_STREAM_ID,
        schema_id=CONTROL_AUTHORED_SCHEMA_ID,
        lane=LaneName.CRITICAL,
        required=True,
        schema_document=MappingProxyType({"schema": CONTROL_AUTHORED_SCHEMA_ID}),
        media_type=CONTROL_AUTHORED_MEDIA_TYPE,
        payload_codec=CONTROL_AUTHORED_PAYLOAD_CODEC,
        attributes=MappingProxyType({"kind": CONTROL_AUTHORED_STREAM_ID}),
        encoder=_encode_chunk,
    )


def control_applied_stream() -> StreamSpec:
    return StreamSpec(
        stream_id=CONTROL_APPLIED_STREAM_ID,
        schema_id=CONTROL_APPLIED_SCHEMA_ID,
        lane=LaneName.CRITICAL,
        required=True,
        schema_document=MappingProxyType({"schema": CONTROL_APPLIED_SCHEMA_ID}),
        media_type=CONTROL_APPLIED_MEDIA_TYPE,
        payload_codec=CONTROL_APPLIED_PAYLOAD_CODEC,
        attributes=MappingProxyType({"kind": CONTROL_APPLIED_STREAM_ID}),
        encoder=_encode_applied_frame,
    )


def lifecycle_stream() -> StreamSpec:
    return _critical_json_stream(
        LIFECYCLE_STREAM_ID,
        "fastsim-run-lifecycle-envelope/1",
        "application/vnd.fastsim.run-lifecycle+json",
    )


def plugin_event_stream() -> StreamSpec:
    return _critical_json_stream(
        PLUGIN_EVENT_STREAM_ID,
        "fastsim-plugin-event-envelope/1",
        "application/vnd.fastsim.plugin-event+json",
    )


def fluid_emission_stream() -> StreamSpec:
    """Return the required portable stream used by managed fluid Replay."""

    return _critical_json_stream(
        FLUID_EMISSION_STREAM_ID,
        FLUID_EMISSION_SCHEMA_ID,
        FLUID_EMISSION_MEDIA_TYPE,
    )


def render_state_stream() -> StreamSpec:
    """Return the required opaque state stream consumed by Replay render mode."""

    return StreamSpec(
        stream_id=RENDER_STATE_STREAM_ID,
        schema_id=RENDER_STATE_SCHEMA_ID,
        lane=LaneName.CRITICAL,
        required=True,
        schema_document=MappingProxyType({"schema": RENDER_STATE_SCHEMA_ID}),
        media_type=RENDER_STATE_MEDIA_TYPE,
        payload_codec=RENDER_STATE_PAYLOAD_CODEC,
        attributes=MappingProxyType({"kind": RENDER_STATE_KIND}),
        encoder=_render_state_payload,
        max_encoded_size_bytes=_MAX_FSR_PAYLOAD_BYTES,
    )


def _render_state_payload(value: object) -> bytes:
    return encode_render_state_payload(value)


def render_state_cadence_stream() -> StreamSpec:
    """Account for Core callbacks where neither payload channel is due."""

    return _critical_json_stream(
        RENDER_STATE_CADENCE_STREAM_ID,
        RENDER_STATE_CADENCE_SCHEMA_ID,
        "application/vnd.fastsim.render-state-cadence+json",
    )


def numeric_observation_stream(*, required: bool) -> StreamSpec:
    return StreamSpec(
        stream_id=OBSERVATION_NUMERIC_STREAM_ID,
        schema_id="fastsim-observation-selection/1",
        lane=LaneName.NUMERIC,
        required=required,
        schema_document=MappingProxyType({"schema": "fastsim-observation-selection/1"}),
        media_type="application/vnd.fastsim.observation+json",
        payload_codec="fastsim-observation-json-v1",
        attributes=MappingProxyType({"kind": OBSERVATION_NUMERIC_STREAM_ID}),
        encoder=encode_portable_json,
    )


def camera_rgb_stream(
    camera_name: str,
    *,
    channel: str,
    shape: tuple[int, int, int],
    required: bool,
    calibration: Mapping[str, Any],
    codec: str = "jpeg",
    quality: int | None = 92,
    preencoded: bool = False,
) -> StreamSpec:
    attributes = {
        "calibration_digest": calibration["calibration_digest"],
        "camera": camera_name,
        "channel": channel,
        "color_space": "srgb",
        "dtype": "uint8",
        "kind": "media",
        "layout": "HWC",
        "pixel_convention": calibration["pixel_convention"],
        "shape": shape,
        "encoding": codec,
    }
    if codec == "jpeg":
        if type(quality) is not int or not 1 <= quality <= 100:
            raise ValueError("JPEG camera stream quality must be an exact integer in [1, 100]")
        attributes["quality"] = quality
        attributes["chroma_subsampling"] = "4:4:4"
        attributes["lossy"] = True
        media_type = "image/jpeg"
        payload_codec = JPEG_RGB_PAYLOAD_CODEC
    elif codec == "png":
        if quality is not None:
            raise ValueError("PNG camera stream does not accept JPEG quality")
        attributes["compression_level"] = 1
        attributes["lossy"] = False
        media_type = "image/png"
        payload_codec = PNG_RGB_PAYLOAD_CODEC
    else:
        raise ValueError("camera stream codec must be 'jpeg' or 'png'")
    return StreamSpec(
        stream_id=f"cameras.{camera_name}.rgb",
        schema_id=CAMERA_RGB_SCHEMA_ID,
        lane=LaneName.MEDIA,
        required=required,
        schema_document=MappingProxyType({"schema": "sensor.camera.rgb@1"}),
        media_type=media_type,
        payload_codec=payload_codec,
        attributes=attributes,
        encoder=_encoded_image_payload if preencoded else RGBImageEncoder(shape, codec=codec, quality=quality),
        max_encoded_size_bytes=_MAX_FSR_PAYLOAD_BYTES,
    )


def _encoded_image_payload(value: object) -> bytes:
    if type(value) is not bytes:
        raise TypeError("pre-encoded camera payload must be immutable bytes")
    if not value.startswith(b"\xff\xd8\xff"):
        raise ValueError("pre-encoded JPEG payload has no JPEG start marker")
    if not value.endswith(b"\xff\xd9"):
        raise ValueError("pre-encoded JPEG payload has no JPEG end marker")
    return value


def camera_intrinsics_stream(
    camera_name: str,
    *,
    channel: str,
    required: bool,
    calibration: Mapping[str, Any],
) -> StreamSpec:
    return _camera_float64_stream(
        stream_id=f"cameras.{camera_name}.intrinsics",
        schema_id=CAMERA_INTRINSICS_SCHEMA_ID,
        schema="sensor.camera.intrinsics@1",
        channel=channel,
        camera_name=camera_name,
        shape=(3, 3),
        unit="pixel",
        required=required,
        calibration=calibration,
    )


def camera_translation_stream(
    camera_name: str,
    *,
    channel: str,
    required: bool,
    calibration: Mapping[str, Any],
) -> StreamSpec:
    return _camera_float64_stream(
        stream_id=f"cameras.{camera_name}.extrinsics.translation",
        schema_id=CAMERA_TRANSLATION_SCHEMA_ID,
        schema="sensor.camera.extrinsics-translation@1",
        channel=channel,
        camera_name=camera_name,
        shape=(3,),
        unit="m",
        required=required,
        calibration=calibration,
        extra={"transform": "T_world_from_camera_optical_cv"},
    )


def camera_quaternion_xyzw_stream(
    camera_name: str,
    *,
    channel: str,
    required: bool,
    calibration: Mapping[str, Any],
) -> StreamSpec:
    return _camera_float64_stream(
        stream_id=f"cameras.{camera_name}.extrinsics.quaternion_xyzw",
        schema_id=CAMERA_QUATERNION_XYZW_SCHEMA_ID,
        schema="sensor.camera.extrinsics-quaternion-xyzw@1",
        channel=channel,
        camera_name=camera_name,
        shape=(4,),
        unit="dimensionless",
        required=required,
        calibration=calibration,
        extra={"quaternion_order": "xyzw", "transform": "T_world_from_camera_optical_cv"},
    )


def _camera_float64_stream(
    *,
    stream_id: str,
    schema_id: str,
    schema: str,
    channel: str,
    camera_name: str,
    shape: tuple[int, ...],
    unit: str,
    required: bool,
    calibration: Mapping[str, Any],
    extra: Mapping[str, Any] | None = None,
) -> StreamSpec:
    attributes: dict[str, Any] = {
        "calibration_digest": calibration["calibration_digest"],
        "camera": camera_name,
        "channel": channel,
        "dtype": "float64",
        "kind": "calibration",
        "shape": shape,
        "unit": unit,
    }
    if extra is not None:
        attributes.update(extra)
    return StreamSpec(
        stream_id=stream_id,
        schema_id=schema_id,
        lane=LaneName.NUMERIC,
        required=required,
        schema_document=MappingProxyType({"schema": schema}),
        media_type="application/octet-stream",
        payload_codec="float64-le",
        attributes=attributes,
        encoder=Float64LEEncoder(shape),
    )


def other_control_streams() -> tuple[StreamSpec, ...]:
    return (
        _critical_json_stream(
            CONTROL_SUBMITTED_STREAM_ID,
            "fastsim-control-submission-attempt/1",
            "application/vnd.fastsim.control-submission+json",
        ),
        _critical_json_stream(
            CONTROL_REJECTED_STREAM_ID,
            "fastsim-control-admission-failure/1",
            "application/vnd.fastsim.control-admission-failure+json",
        ),
        _critical_json_stream(
            CONTROL_EVENT_STREAM_ID,
            "fastsim-control-event/1",
            "application/vnd.fastsim.control-event+json",
        ),
        StreamSpec(
            stream_id=CONTROL_RESULT_STREAM_ID,
            schema_id="fastsim-control-result/1",
            lane=LaneName.CRITICAL,
            required=True,
            schema_document=MappingProxyType({"schema": "fastsim-control-result/1"}),
            media_type="application/vnd.fastsim.control-result+json",
            payload_codec="fastsim-control-result-json-v1",
            attributes=MappingProxyType({"kind": CONTROL_RESULT_STREAM_ID}),
            encoder=_encode_chunk_result,
        ),
    )


def control_streams() -> tuple[StreamSpec, ...]:
    return (control_authored_stream(), control_applied_stream(), *other_control_streams())


def _encode_chunk_result(value: object) -> bytes:
    from fastsim.control import encode_chunk_result

    return encode_chunk_result(value)  # type: ignore[arg-type]


def _critical_json_stream(stream_id: str, schema_id: str, media_type: str) -> StreamSpec:
    return StreamSpec(
        stream_id=stream_id,
        schema_id=schema_id,
        lane=LaneName.CRITICAL,
        required=True,
        schema_document=MappingProxyType({"schema": schema_id}),
        media_type=media_type,
        payload_codec="fastsim-portable-json-v1",
        attributes=MappingProxyType({"kind": stream_id}),
        encoder=encode_portable_json,
    )


__all__ = (
    "CAMERA_INTRINSICS_SCHEMA_ID",
    "CAMERA_QUATERNION_XYZW_SCHEMA_ID",
    "CAMERA_RGB_SCHEMA_ID",
    "CAMERA_TRANSLATION_SCHEMA_ID",
    "CONTROL_APPLIED_MEDIA_TYPE",
    "CONTROL_APPLIED_PAYLOAD_CODEC",
    "CONTROL_APPLIED_SCHEMA_ID",
    "CONTROL_APPLIED_STREAM_ID",
    "CONTROL_AUTHORED_MEDIA_TYPE",
    "CONTROL_AUTHORED_PAYLOAD_CODEC",
    "CONTROL_AUTHORED_SCHEMA_ID",
    "CONTROL_AUTHORED_STREAM_ID",
    "CONTROL_EVENT_STREAM_ID",
    "CONTROL_REJECTED_STREAM_ID",
    "CONTROL_RESULT_STREAM_ID",
    "CONTROL_SUBMITTED_STREAM_ID",
    "FLUID_EMISSION_MEDIA_TYPE",
    "FLUID_EMISSION_PAYLOAD_CODEC",
    "FLUID_EMISSION_SCHEMA_ID",
    "FLUID_EMISSION_STREAM_ID",
    "JPEG_RGB_PAYLOAD_CODEC",
    "LIFECYCLE_STREAM_ID",
    "OBSERVATION_NUMERIC_STREAM_ID",
    "PLUGIN_EVENT_STREAM_ID",
    "PNG_RGB_PAYLOAD_CODEC",
    "RENDER_STATE_CADENCE_SCHEMA_ID",
    "RENDER_STATE_CADENCE_STREAM_ID",
    "RENDER_STATE_KIND",
    "RENDER_STATE_MEDIA_TYPE",
    "RENDER_STATE_PAYLOAD_CODEC",
    "RENDER_STATE_SCHEMA_ID",
    "RENDER_STATE_STREAM_ID",
    "camera_intrinsics_stream",
    "camera_quaternion_xyzw_stream",
    "camera_rgb_stream",
    "camera_translation_stream",
    "control_applied_stream",
    "control_authored_stream",
    "control_streams",
    "fluid_emission_stream",
    "lifecycle_stream",
    "numeric_observation_stream",
    "other_control_streams",
    "plugin_event_stream",
    "render_state_cadence_stream",
    "render_state_stream",
)
