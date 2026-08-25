"""Stable FSR stream identities and codecs shared with Replay."""

from __future__ import annotations

from types import MappingProxyType

from .codecs import encode_portable_json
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
    "LIFECYCLE_STREAM_ID",
    "OBSERVATION_NUMERIC_STREAM_ID",
    "PLUGIN_EVENT_STREAM_ID",
    "control_applied_stream",
    "control_authored_stream",
    "control_streams",
    "lifecycle_stream",
    "numeric_observation_stream",
    "other_control_streams",
    "plugin_event_stream",
)
