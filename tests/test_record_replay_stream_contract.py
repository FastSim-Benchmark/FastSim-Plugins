from __future__ import annotations

import io
from collections.abc import Mapping
from types import SimpleNamespace

import pytest
from fastsim.control import (
    ActuatorResource,
    AppliedControlFrame,
    AppliedTrackCommand,
    ChunkExecutionPolicy,
    ChunkResult,
    ChunkStatus,
    CommandSpaceId,
    ControlChunk,
    ControlFrame,
    ControllerId,
    ControlObservationRef,
    ControlProvenance,
    ControlTrack,
    ResourceGroupId,
    TrackResult,
    WorldDependencyStamp,
)
from fastsim_plugin_record.streams import (
    camera_intrinsics_stream,
    camera_quaternion_xyzw_stream,
    camera_rgb_stream,
    camera_translation_stream,
    control_streams,
    lifecycle_stream,
    numeric_observation_stream,
    plugin_event_stream,
)
from fastsim_plugin_replay.codecs import decode_payload
from fastsim_plugin_replay.errors import ReplayCodecError
from fastsim_plugin_replay.model import NumericFrame, RGBFrame
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_recording_format import FSRWriter, StreamDefinition


def _control_chunk() -> ControlChunk:
    return ControlChunk(
        run_id="run-1",
        chunk_id="chunk-1",
        session_id="session-1",
        generation=1,
        dependency=WorldDependencyStamp(1, "scene-digest", "collision-digest"),
        observation=ControlObservationRef(
            run_id="run-1",
            generation=1,
            sim_tick=1,
            sim_time_s=0.1,
            sequence=1,
            captured_monotonic_ns=1,
            schema_version="fastsim-observation/1",
        ),
        tracks=(
            ControlTrack(
                track_id="arm",
                resource=ActuatorResource("robots.droid", ResourceGroupId("arm")),
                controller=ControllerId("joint.passthrough@1"),
                command_space=CommandSpaceId("joint.position@1"),
                frames=(
                    ControlFrame(
                        time_from_start_s=0.0,
                        axes=("joint_1",),
                        values=(0.25,),
                        units=("rad",),
                    ),
                ),
            ),
        ),
        execution=ChunkExecutionPolicy(),
        provenance=ControlProvenance("record-replay-contract-test", "1", "request-1"),
    )


def _applied_frame() -> AppliedControlFrame:
    command = AppliedTrackCommand(
        track_id="arm",
        resource=ActuatorResource("robots.droid", ResourceGroupId("arm")),
        controller=ControllerId("joint.passthrough@1"),
        command_space=CommandSpaceId("joint.position@1"),
        axes=("joint_1",),
        values=(0.25,),
        units=("rad",),
        frame=None,
    )
    return AppliedControlFrame("chunk-1", "session-1", 1, 1, 0.1, 0.0, (command,))


def _chunk_result() -> ChunkResult:
    return ChunkResult(
        chunk_id="chunk-1",
        session_id="session-1",
        status=ChunkStatus.SUCCEEDED,
        accepted_sequence=1,
        accepted_tick=1,
        started_tick=1,
        finished_tick=1,
        planned_frames=1,
        applied_batches=1,
        applied_frames=1,
        track_results=(TrackResult("arm", 1, 1, 1, 0),),
        final_observation=None,
    )


def _camera_envelope(*, dtype: str, shape: tuple[int, ...], value: object) -> SimpleNamespace:
    return SimpleNamespace(sample=SimpleNamespace(dtype=dtype, shape=shape, value=value))


def test_every_official_record_stream_classifies_and_decodes_through_public_replay() -> None:
    calibration = {
        "calibration_digest": "c" * 64,
        "distortion_model": "none",
        "distortion_parameters": (),
        "far_plane_m": 20.0,
        "height_px": 2,
        "horizontal_fov_degrees": 58.0,
        "near_plane_m": 0.05,
        "optical_frame_convention": "opencv",
        "pixel_convention": "center",
        "projection_model": "pinhole",
        "width_px": 3,
    }
    specs = (
        lifecycle_stream(),
        plugin_event_stream(),
        *control_streams(),
        numeric_observation_stream(required=True),
        camera_intrinsics_stream(
            "overview", channel="sensors.overview.camera.intrinsics", required=True, calibration=calibration
        ),
        camera_translation_stream(
            "overview", channel="sensors.overview.camera.translation", required=True, calibration=calibration
        ),
        camera_quaternion_xyzw_stream(
            "overview", channel="sensors.overview.camera.quaternion", required=True, calibration=calibration
        ),
        camera_rgb_stream(
            "overview",
            channel="sensors.overview.camera.rgb",
            shape=(2, 3, 3),
            required=True,
            calibration=calibration,
        ),
    )
    values: dict[str, object] = {
        "run.lifecycle": {"event_kind": "started"},
        "plugin.events": {"event_kind": "ready"},
        "control.authored": _control_chunk(),
        "control.applied": _applied_frame(),
        "control.submitted": {"chunk_id": "chunk-1"},
        "control.rejected": {"chunk_id": "chunk-2", "reason_code": "conflict"},
        "control.events": {"event_kind": "admitted"},
        "control.results": _chunk_result(),
        "observations.numeric": {"robots.droid.joint_position": [0.25]},
        "cameras.overview.intrinsics": _camera_envelope(
            dtype="float64", shape=(3, 3), value=(100.0, 0.0, 1.5, 0.0, 100.0, 1.0, 0.0, 0.0, 1.0)
        ),
        "cameras.overview.extrinsics.translation": _camera_envelope(dtype="float64", shape=(3,), value=(0.1, 0.2, 0.3)),
        "cameras.overview.extrinsics.quaternion_xyzw": _camera_envelope(
            dtype="float64", shape=(4,), value=(0.0, 0.0, 0.0, 1.0)
        ),
        "cameras.overview.rgb": _camera_envelope(dtype="uint8", shape=(2, 3, 3), value=bytes(range(18))),
    }
    expected_kinds = {
        "run.lifecycle": "lifecycle",
        "plugin.events": "event",
        "control.authored": "control.authored",
        "control.applied": "control.applied",
        "control.submitted": "control.submitted",
        "control.rejected": "control.rejected",
        "control.events": "control.events",
        "control.results": "control.results",
        "observations.numeric": "observation",
        "cameras.overview.intrinsics": "calibration",
        "cameras.overview.extrinsics.translation": "calibration",
        "cameras.overview.extrinsics.quaternion_xyzw": "calibration",
        "cameras.overview.rgb": "media",
    }

    port = io.BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "run-1"})
    for spec in specs:
        writer.define_schema(spec.schema_id, spec.schema_document)
        writer.define_stream(
            spec.stream_id,
            spec.schema_id,
            required=spec.required,
            media_type=spec.media_type,
            payload_codec=spec.payload_codec,
            attributes=spec.attributes,
        )
    for record_sequence, spec in enumerate(specs, 1):
        writer.write_record(
            spec.stream_id,
            record_sequence=record_sequence,
            source_sequence=1,
            generation=1,
            tick=1,
            sim_time_s=0.1,
            payload=spec.encoder(values[spec.stream_id]),
        )
    writer.finalize(
        completion={"status": "succeeded"},
        last_record_sequence=len(specs),
        command_replayable=True,
    )
    port.seek(0)

    with ReplayReader(port) as reader:
        records = tuple(reader.seek(spec.stream_id, generation=1, tick=1) for spec in specs)

    assert all(record is not None for record in records)
    records = tuple(record for record in records if record is not None)

    assert {record.stream.stream_id: record.kind for record in records} == expected_kinds
    decoded = {record.stream.stream_id: record.decoded for record in records}
    for stream_id in (
        "run.lifecycle",
        "plugin.events",
        "control.authored",
        "control.applied",
        "control.submitted",
        "control.rejected",
        "control.events",
        "control.results",
        "observations.numeric",
    ):
        assert isinstance(decoded[stream_id], Mapping)
    assert isinstance(decoded["cameras.overview.intrinsics"], NumericFrame)
    assert isinstance(decoded["cameras.overview.extrinsics.translation"], NumericFrame)
    assert isinstance(decoded["cameras.overview.extrinsics.quaternion_xyzw"], NumericFrame)
    rgb = decoded["cameras.overview.rgb"]
    assert isinstance(rgb, RGBFrame)
    assert (rgb.width, rgb.height) == (3, 2)
    assert max(abs(actual - expected) for actual, expected in zip(rgb.pixels_rgb24, bytes(range(18)), strict=True)) <= 1


def test_unknown_payload_codec_remains_fail_closed() -> None:
    stream = StreamDefinition(
        stream_id="observations.vendor",
        record_schema_id="fastsim-observation-vendor/1",
        required=False,
        media_type="application/octet-stream",
        payload_codec="vendor-unknown-v1",
        attributes={"kind": "observation"},
    )
    with pytest.raises(ReplayCodecError, match="unsupported FSR payload codec"):
        decode_payload(stream, b"{}")
