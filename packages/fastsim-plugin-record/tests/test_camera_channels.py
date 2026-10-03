from __future__ import annotations

import struct
from dataclasses import dataclass, replace

import numpy as np
import pytest
from fastsim.runtime import (
    EncodedMediaDescriptor,
    EncodedMediaFrame,
    EntityId,
    Freshness,
    ObservationChannelEnvelope,
    ObservationChannelGenerationBarrier,
    ObservationKey,
    ObservationSample,
)
from fastsim_recording_format import GapRecord, RGBFrame, StreamDefinition, decode_payload

from fastsim_plugin_record.channels import (
    ObservationChannelConfigurationError,
    build_observation_capture_plan,
)
from fastsim_plugin_record.codecs import Float64LEEncoder, RGB24Encoder, RGBImageEncoder
from fastsim_plugin_record.config import RecordConfig
from fastsim_plugin_record.model import ImmutableEnvelope, LaneName
from fastsim_plugin_record.pumps import SOURCE_MEDIA, MediaTranslator, ObservationChannelTranslator
from fastsim_plugin_record.streams import OBSERVATION_NUMERIC_STREAM_ID

_DIGEST = "a" * 64
_RGB = "sensors.overview.camera.rgb"
_K = "sensors.overview.camera.intrinsics"
_T = "sensors.overview.camera.extrinsics.translation"
_Q = "sensors.overview.camera.extrinsics.quaternion_xyzw"


def _config(
    *,
    cameras: dict[str, object] | None = None,
    observation_mode: str = "none",
    observations: dict[str, object] | None = None,
) -> RecordConfig:
    return RecordConfig.from_mapping(
        {
            "output": {"name": "record.fsr"},
            "streams": {
                "lifecycle": True,
                "events": True,
                "control": True,
                "observations": {
                    "mode": observation_mode,
                    "include": {} if observations is None else observations,
                },
                "cameras": {} if cameras is None else cameras,
                "render_state": {"enabled": False, "rate_hz": 30.0},
            },
            "queues": {
                "critical": {"max_items": 64, "max_bytes": 8_388_608, "overload": "fail_run"},
                "numeric": {"max_items": 64, "max_bytes": 8_388_608, "overload": "fail_run"},
                "media": {"max_items": 8, "max_bytes": 8_388_608, "overload": "fail_run"},
            },
            "batching": {"max_items": 8, "max_bytes": 1_048_576, "max_sim_duration_s": 1.0},
            "finalize": {"requested_timeout_s": 5.0, "preserve_incomplete": True, "postprocessors": {}},
        }
    )


def _camera_selection(
    *,
    required: bool = True,
    every_n_samples: int = 1,
    encoding: str | None = None,
    quality: int | None = None,
) -> dict[str, object]:
    selection: dict[str, object] = {
        "rgb": _RGB,
        "intrinsics": _K,
        "translation": _T,
        "quaternion_xyzw": _Q,
        "required": required,
        "every_n_samples": every_n_samples,
    }
    if encoding is not None:
        selection["encoding"] = encoding
    if quality is not None:
        selection["quality"] = quality
    return {"overview": selection}


def _calibration(*, digest: str = _DIGEST) -> dict[str, object]:
    return {
        "calibration_digest": digest,
        "distortion_model": "none",
        "distortion_parameters": [],
        "far_plane_m": 20.0,
        "height_px": 2,
        "horizontal_fov_degrees": 58.0,
        "near_plane_m": 0.05,
        "optical_frame_convention": "opencv",
        "parent_entity_id": "robots.droid",
        "parent_link_name": "camera_link",
        "pixel_convention": "center",
        "pose_orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "pose_position_m": [0.1, 0.0, 0.8],
        "projection_model": "pinhole",
        "width_px": 3,
    }


def _camera_descriptors(*, digest: str = _DIGEST) -> tuple[dict[str, object], ...]:
    calibration = _calibration(digest=digest)
    return (
        _descriptor(_RGB, "sensor.camera.rgb@1", "uint8", [2, 3, 3], "pixel", "sensor", calibration),
        _descriptor(_K, "sensor.camera.intrinsics@1", "float64", [3, 3], "pixel", "sensor", calibration),
        _descriptor(_T, "sensor.camera.extrinsics-translation@1", "float64", [3], "m", "world", calibration),
        _descriptor(
            _Q,
            "sensor.camera.extrinsics-quaternion-xyzw@1",
            "float64",
            [4],
            "dimensionless",
            "world",
            calibration,
        ),
    )


def _descriptor(
    key: str,
    schema: str,
    dtype: str,
    shape: list[int],
    unit: str,
    frame: str,
    provenance: dict[str, object] | None = None,
) -> dict[str, object]:
    return {
        "key": key,
        "entity_id": "sensors.overview",
        "schema": schema,
        "dtype": dtype,
        "shape": shape,
        "unit": unit,
        "frame": frame,
        "provenance": {} if provenance is None else dict(provenance),
    }


def _manifest(descriptors: tuple[dict[str, object], ...] = ()) -> dict[str, object]:
    return {"run_id": "run-1", "observations": list(descriptors)}


def _sample(
    channel: str,
    *,
    schema: str,
    dtype: str,
    shape: tuple[int, ...],
    unit: str,
    frame: str,
    value: object | None,
    sequence: int,
    provenance: dict[str, object] | None = None,
    generation: int = 1,
    sim_tick: int = 10,
) -> ObservationSample:
    return ObservationSample(
        key=ObservationKey(channel),
        entity_id=EntityId("sensors.overview"),
        value=value,
        schema=schema,
        schema_version="1",
        shape=shape,
        dtype=dtype,
        frame=frame,
        unit=unit,
        provider="unirobosim.camera",
        provider_version="1",
        run_id="run-1",
        generation=generation,
        sim_tick=sim_tick,
        sim_time_s=sim_tick / 20.0,
        sequence=sequence,
        captured_monotonic_ns=1234,
        provenance={} if provenance is None else provenance,
        freshness=Freshness.MISSING if value is None else Freshness.FRESH,
    )


def _envelope(
    sample: ObservationSample,
    *,
    record_sequence: int,
    channel_sequence: int,
    capture_sequence: int | None = None,
) -> ObservationChannelEnvelope:
    return ObservationChannelEnvelope(
        run_id=sample.run_id,
        generation=sample.generation,
        sim_tick=sample.sim_tick,
        sim_time_s=sample.sim_time_s,
        sequence=sample.sequence,
        channel_sequence=channel_sequence,
        captured_monotonic_ns=sample.captured_monotonic_ns,
        sample=sample,
        record_sequence=record_sequence,
        capture_sequence=channel_sequence if capture_sequence is None else capture_sequence,
    )


def _intrinsics_sample(
    *,
    digest: str = _DIGEST,
    values: object = ((1.0, 0.0, 1.5), (0.0, 1.0, 1.0), (0.0, 0.0, 1.0)),
    generation: int = 1,
    sim_tick: int = 0,
    sequence: int = 1,
    calibration_change: dict[str, object] | None = None,
) -> ObservationSample:
    provenance = _calibration(digest=digest)
    if calibration_change is not None:
        provenance.update(calibration_change)
    return _sample(
        _K,
        schema="sensor.camera.intrinsics@1",
        dtype="float64",
        shape=(3, 3),
        unit="pixel",
        frame="sensor",
        value=values,
        sequence=sequence,
        provenance=provenance,
        generation=generation,
        sim_tick=sim_tick,
    )


def _rgb_sample(
    *,
    digest: str = _DIGEST,
    generation: int = 1,
    sim_tick: int = 0,
    sequence: int = 1,
    value: object | None = bytes(range(18)),
) -> ObservationSample:
    return _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=value,
        sequence=sequence,
        provenance=_calibration(digest=digest),
        generation=generation,
        sim_tick=sim_tick,
    )


def test_empty_capture_configuration_has_no_streams_and_no_media_lane() -> None:
    plan = build_observation_capture_plan(_config(), _manifest())
    assert plan.enabled is False
    assert plan.has_media is False
    assert plan.routes == {}
    assert plan.streams == ()


def test_camera_plan_defines_exact_rgb_and_calibration_streams() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    assert plan.channels == frozenset({_RGB, _K, _T, _Q})
    assert plan.has_media is True
    assert [(stream.stream_id, stream.lane) for stream in plan.streams] == [
        (OBSERVATION_NUMERIC_STREAM_ID, LaneName.NUMERIC),
        ("cameras.overview.rgb", LaneName.MEDIA),
        ("cameras.overview.intrinsics", LaneName.NUMERIC),
        ("cameras.overview.extrinsics.translation", LaneName.NUMERIC),
        ("cameras.overview.extrinsics.quaternion_xyzw", LaneName.NUMERIC),
    ]
    rgb = plan.streams[1]
    assert rgb.media_type == "image/jpeg"
    assert rgb.payload_codec == "jpeg-rgb24-srgb"
    assert rgb.attributes["shape"] == (2, 3, 3)
    assert rgb.attributes["calibration_digest"] == _DIGEST
    assert rgb.attributes["encoding"] == "jpeg"
    assert rgb.attributes["quality"] == 92
    assert rgb.attributes["chroma_subsampling"] == "4:4:4"
    assert rgb.attributes["lossy"] is True
    assert isinstance(rgb.encoder, RGBImageEncoder)
    assert rgb.max_encoded_size_bytes == 64 << 20


def test_preencoded_media_is_routed_without_reencoding() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
        encoded_media_channels=frozenset({_RGB}),
    )
    descriptor = EncodedMediaDescriptor(
        alias="overview",
        source_channel=_RGB,
        entity_id="sensors.overview",
        width_px=3,
        height_px=2,
        media_type="image/jpeg",
        encoding="jpeg",
        quality=92,
        color_space="srgb",
        chroma_subsampling="4:4:4",
        calibration_digest=_DIGEST,
        required=True,
    )
    payload = b"\xff\xd8\xffencoded-on-gpu\xff\xd9"
    frame = EncodedMediaFrame(
        run_id="run-1",
        generation=1,
        sim_tick=2,
        sim_time_s=2 / 60,
        media_sequence=1,
        record_sequence=7,
        captured_monotonic_ns=1,
        descriptor=descriptor,
        payload=payload,
    )

    emission = MediaTranslator(plan, (descriptor,))(frame)
    rgb = next(stream for stream in plan.streams if stream.stream_id == "cameras.overview.rgb")

    assert emission.source == SOURCE_MEDIA
    assert emission.source_sequence == 1
    assert emission.capture.payload is payload
    assert rgb.encoder(emission.capture.payload) is payload


def test_png_opt_in_is_lossless_and_has_no_jpeg_quality_metadata() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection(encoding="png")),
        _manifest(_camera_descriptors()),
    )
    stream = plan.streams[1]
    payload = stream.encoder(_envelope(_rgb_sample(), record_sequence=1, channel_sequence=1))
    assert isinstance(payload, bytes) and payload.startswith(b"\x89PNG\r\n\x1a\n")
    assert stream.media_type == "image/png"
    assert stream.payload_codec == "png-rgb24-srgb"
    assert stream.attributes["encoding"] == "png"
    assert stream.attributes["compression_level"] == 1
    assert stream.attributes["lossy"] is False
    assert "chroma_subsampling" not in stream.attributes
    assert "quality" not in stream.attributes
    definition = StreamDefinition(
        stream_id=stream.stream_id,
        record_schema_id=stream.schema_id,
        required=stream.required,
        media_type=stream.media_type,
        payload_codec=stream.payload_codec,
        attributes=stream.attributes,
    )
    assert decode_payload(definition, payload) == RGBFrame(width=3, height=2, pixels_rgb24=bytes(range(18)))


@pytest.mark.parametrize(
    ("mutation", "message"),
    [
        (lambda values: values.__setitem__(0, {**values[0], "dtype": "float32"}), "dtype"),
        (
            lambda values: values.__setitem__(1, {**values[1], "provenance": {}}),
            "calibration provenance",
        ),
        (
            lambda values: values.__setitem__(3, {**values[3], "provenance": _calibration(digest="b" * 64)}),
            "disagree on calibration_digest",
        ),
        (
            lambda values: values.__setitem__(
                2,
                {
                    **values[2],
                    "provenance": {**_calibration(), "near_plane_m": 0.1},
                },
            ),
            "disagree on calibration fields",
        ),
    ],
)
def test_camera_plan_fails_closed_on_manifest_drift(mutation: object, message: str) -> None:
    values = list(_camera_descriptors())
    assert callable(mutation)
    mutation(values)
    with pytest.raises(ObservationChannelConfigurationError, match=message):
        build_observation_capture_plan(
            _config(cameras=_camera_selection()),
            _manifest(tuple(values)),
        )


def test_record_downsampling_fails_before_any_record_sequence_can_be_allocated() -> None:
    with pytest.raises(ValueError, match="every_n_samples"):
        _config(cameras=_camera_selection(every_n_samples=2))


def test_explicit_rgb_cannot_bypass_the_camera_media_contract() -> None:
    config = _config(
        observation_mode="explicit",
        observations={
            "rgb": {"channel": _RGB, "required": True, "every_n_samples": 1},
        },
    )
    with pytest.raises(ObservationChannelConfigurationError, match=r"streams\.cameras"):
        build_observation_capture_plan(config, _manifest(_camera_descriptors()))


def test_locked_demand_filters_other_plugins_media_descriptors_before_route_creation() -> None:
    depth = _descriptor(
        "sensors.other.camera.depth",
        "sensor.camera.depth@1",
        "float32",
        [2, 3],
        "m",
        "sensor",
    )
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection(), observation_mode="all_numeric"),
        _manifest((*_camera_descriptors(), depth)),
        locked_channels=(_RGB, _K, _T, _Q),
    )
    assert plan.channels == frozenset({_RGB, _K, _T, _Q})


def test_numeric_route_rejects_a_json_payload_bound_above_64_mib() -> None:
    huge = _descriptor(
        "robot.large_numeric",
        "robot.large-numeric@1",
        "uint8",
        [51_000_000],
        "dimensionless",
        "base",
    )
    config = _config(
        observation_mode="explicit",
        observations={
            "large": {"channel": "robot.large_numeric", "required": True, "every_n_samples": 1},
        },
    )
    with pytest.raises(ObservationChannelConfigurationError, match="64 MiB"):
        build_observation_capture_plan(config, _manifest((huge,)))


def test_rgb_encoder_reuses_the_core_immutable_buffer_without_copy() -> None:
    source = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
    sample = _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=source,
        sequence=1,
        provenance=_calibration(),
    )
    envelope = _envelope(sample, record_sequence=1, channel_sequence=1)
    encoded = RGB24Encoder((2, 3, 3))(envelope)
    assert isinstance(sample.value, np.ndarray)
    assert encoded.readonly is True
    assert encoded.c_contiguous is True
    assert encoded.ndim == 1
    assert encoded.nbytes == 18
    assert encoded.obj is sample.value
    assert np.shares_memory(np.frombuffer(encoded, dtype=np.uint8), sample.value)
    assert bytes(encoded) == bytes(range(18))


@dataclass(frozen=True, slots=True)
class _RawSample:
    dtype: str
    shape: tuple[int, ...]
    value: object


@dataclass(frozen=True, slots=True)
class _RawEnvelope:
    sample: _RawSample


def test_rgb_encoder_rejects_a_mutable_or_wrong_sized_buffer() -> None:
    encoder = RGB24Encoder((2, 3, 3))
    with pytest.raises(TypeError, match="immutable"):
        encoder(_RawEnvelope(_RawSample("uint8", (2, 3, 3), bytearray(18))))
    with pytest.raises(ValueError, match="expected 18"):
        encoder(_RawEnvelope(_RawSample("uint8", (2, 3, 3), bytes(17))))


def test_float64_encoder_is_exact_little_endian_and_rejects_nonfinite_values() -> None:
    encoder = Float64LEEncoder((3,))
    encoded = encoder(_RawEnvelope(_RawSample("float64", (3,), (1.25, -2.0, 3.5))))
    assert encoded == struct.pack("<3d", 1.25, -2.0, 3.5)
    with pytest.raises(ValueError, match="finite"):
        encoder(_RawEnvelope(_RawSample("float64", (3,), (1.0, float("nan"), 3.0))))


def test_channel_translator_accepts_same_tick_rgb_before_intrinsics_without_reordering() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    rgb_sample = _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=bytes(range(18)),
        sequence=7,
        provenance=_calibration(),
        sim_tick=0,
    )
    rgb = translator(_envelope(rgb_sample, record_sequence=3, channel_sequence=101, capture_sequence=1))
    assert rgb.source_sequence == 1
    assert rgb.capture.stream_id == "cameras.overview.rgb"
    assert rgb.capture.record_sequence == 3
    assert rgb.capture.source_sequence == 1
    assert rgb.capture.attributes["channel_sequence"] == 101
    assert rgb.capture.attributes["capture_sequence"] == 1
    assert rgb.capture.attributes["observation_sequence"] == 7
    assert rgb.capture.attributes["calibration_digest"] == _DIGEST
    assert isinstance(rgb.capture.payload, ImmutableEnvelope)
    assert rgb.capture.payload.value is not None

    k_sample = _intrinsics_sample(sequence=7)
    intrinsics = translator(_envelope(k_sample, record_sequence=4, channel_sequence=103, capture_sequence=2))
    assert intrinsics.capture.stream_id == "cameras.overview.intrinsics"
    assert intrinsics.capture.source_sequence == 1
    stream = next(item for item in plan.streams if item.stream_id == intrinsics.capture.stream_id)
    assert isinstance(intrinsics.capture.payload, ImmutableEnvelope)
    assert stream.encoder(intrinsics.capture.payload.value) == struct.pack(
        "<9d", 1.0, 0.0, 1.5, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0
    )
    translator.validate_terminal()


def test_channel_generation_barrier_is_a_numeric_record_and_advances_the_feed_fence() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    barrier = ObservationChannelGenerationBarrier(
        run_id="run-1",
        previous_generation=1,
        generation=2,
        channel_sequence=101,
        captured_monotonic_ns=2000,
        record_sequence=9,
        capture_sequence=1,
    )
    emission = translator(barrier)
    assert emission.source_sequence == 1
    assert emission.capture.stream_id == OBSERVATION_NUMERIC_STREAM_ID
    assert emission.capture.record_sequence == 9
    assert emission.capture.generation == 2
    assert emission.capture.tick == 0
    assert emission.capture.attributes == {
        "barrier": True,
        "channel_sequence": 101,
        "capture_sequence": 1,
        "previous_generation": 1,
    }


def test_optional_missing_camera_sample_becomes_an_exact_fsr_gap() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection(required=False)),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    sample = _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=None,
        sequence=3,
        provenance=_calibration(),
    )
    emission = translator(_envelope(sample, record_sequence=11, channel_sequence=1))
    assert isinstance(emission.capture, GapRecord)
    assert emission.capture.stream_id == "cameras.overview.rgb"
    assert emission.capture.reason == "sample_unavailable"
    assert emission.capture.first_record_sequence == emission.capture.last_record_sequence == 11
    assert emission.capture.first_source_sequence == emission.capture.last_source_sequence == 1
    assert emission.capture.byte_count == 18


def test_required_missing_camera_sample_fails_closed() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    sample = _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=None,
        sequence=3,
        provenance=_calibration(),
    )
    with pytest.raises(RuntimeError, match="required camera channel"):
        ObservationChannelTranslator(plan)(_envelope(sample, record_sequence=11, channel_sequence=1))


@pytest.mark.parametrize(
    "sample_change",
    (
        {"frame": "base"},
        {"entity_id": EntityId("sensors.other")},
    ),
    ids=("frame", "entity"),
)
def test_channel_sample_frame_and_entity_are_locked_to_the_manifest(sample_change: dict[str, object]) -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    sample = _sample(
        _RGB,
        schema="sensor.camera.rgb@1",
        dtype="uint8",
        shape=(2, 3, 3),
        unit="pixel",
        frame="sensor",
        value=bytes(range(18)),
        sequence=3,
        provenance=_calibration(),
    )
    changed = replace(sample, **sample_change)
    with pytest.raises(RuntimeError, match="differs"):
        ObservationChannelTranslator(plan)(_envelope(changed, record_sequence=11, channel_sequence=1))


def test_initial_intrinsics_are_locked_to_the_manifest_calibration() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    sample = _intrinsics_sample(digest="b" * 64)
    with pytest.raises(RuntimeError, match="initial intrinsics differ from the Manifest descriptor"):
        ObservationChannelTranslator(plan)(_envelope(sample, record_sequence=11, channel_sequence=1))


def test_intrinsics_first_then_rgb_reuses_the_declared_digest() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    rgb = translator(_envelope(_rgb_sample(), record_sequence=2, channel_sequence=2))
    assert rgb.capture.attributes["calibration_digest"] == _DIGEST
    translator.validate_terminal()


def test_dynamic_intrinsics_declare_a_new_digest_for_later_rgb_records() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    changed_digest = "b" * 64
    declaration = translator(
        _envelope(
            _intrinsics_sample(
                digest=changed_digest,
                values=((2.0, 0.0, 1.5), (0.0, 2.0, 1.0), (0.0, 0.0, 1.0)),
                sim_tick=5,
                sequence=2,
                calibration_change={"horizontal_fov_degrees": 45.0},
            ),
            record_sequence=2,
            channel_sequence=2,
        )
    )
    calibration = declaration.capture.attributes["calibration"]
    assert calibration["calibration_digest"] == changed_digest
    assert calibration["horizontal_fov_degrees"] == 45.0
    assert declaration.capture.attributes["calibration_declaration"] is True
    rgb = translator(
        _envelope(
            _rgb_sample(digest=changed_digest, sim_tick=5, sequence=2),
            record_sequence=3,
            channel_sequence=3,
        )
    )
    assert rgb.capture.attributes["calibration_digest"] == changed_digest
    translator.validate_terminal()


@pytest.mark.parametrize(
    ("channel", "schema", "shape", "unit", "frame", "value"),
    (
        (
            _T,
            "sensor.camera.extrinsics-translation@1",
            (3,),
            "m",
            "world",
            (0.1, 0.2, 0.3),
        ),
        (
            _Q,
            "sensor.camera.extrinsics-quaternion-xyzw@1",
            (4,),
            "dimensionless",
            "world",
            (0.0, 0.0, 0.0, 1.0),
        ),
    ),
    ids=("translation", "quaternion"),
)
def test_dynamic_extrinsics_can_forward_reference_same_tick_intrinsics(
    channel: str,
    schema: str,
    shape: tuple[int, ...],
    unit: str,
    frame: str,
    value: object,
) -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    changed_digest = "b" * 64
    sample = _sample(
        channel,
        schema=schema,
        dtype="float64",
        shape=shape,
        unit=unit,
        frame=frame,
        value=value,
        sequence=2,
        provenance=_calibration(digest=changed_digest),
        sim_tick=5,
    )
    reference = translator(_envelope(sample, record_sequence=2, channel_sequence=2))
    assert reference.capture.attributes["calibration_digest"] == changed_digest
    translator(
        _envelope(
            _intrinsics_sample(digest=changed_digest, sim_tick=5, sequence=2),
            record_sequence=3,
            channel_sequence=3,
        )
    )
    translator.validate_terminal()


def test_one_digest_cannot_identify_different_intrinsics_facts() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    conflicting = _intrinsics_sample(
        values=((2.0, 0.0, 1.5), (0.0, 2.0, 1.0), (0.0, 0.0, 1.0)),
    )
    with pytest.raises(RuntimeError, match="identifies different calibration facts"):
        translator(_envelope(conflicting, record_sequence=2, channel_sequence=2))


def test_pending_rgb_digest_must_be_declared_before_the_next_tick() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    translator(
        _envelope(
            _rgb_sample(digest="b" * 64, sim_tick=5, sequence=2),
            record_sequence=2,
            channel_sequence=2,
        )
    )
    with pytest.raises(RuntimeError, match="crossed a committed tick"):
        translator(
            _envelope(
                _rgb_sample(sim_tick=6, sequence=3),
                record_sequence=3,
                channel_sequence=3,
            )
        )


def test_pending_digest_and_same_tick_intrinsics_must_agree() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    translator(
        _envelope(
            _rgb_sample(digest="b" * 64, sim_tick=5, sequence=2),
            record_sequence=2,
            channel_sequence=2,
        )
    )
    with pytest.raises(RuntimeError, match="differs from the same-tick pending digest"):
        translator(
            _envelope(
                _intrinsics_sample(digest="c" * 64, sim_tick=5, sequence=2),
                record_sequence=3,
                channel_sequence=3,
            )
        )


def test_generation_barrier_rejects_an_unresolved_camera_digest() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    translator(
        _envelope(
            _rgb_sample(digest="b" * 64, sim_tick=5, sequence=2),
            record_sequence=2,
            channel_sequence=2,
        )
    )
    barrier = ObservationChannelGenerationBarrier(
        run_id="run-1",
        previous_generation=1,
        generation=2,
        channel_sequence=3,
        captured_monotonic_ns=2000,
        record_sequence=3,
        capture_sequence=3,
    )
    with pytest.raises(RuntimeError, match="never declared by intrinsics"):
        translator(barrier)


def test_terminal_validation_rejects_an_unresolved_camera_digest() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    translator(
        _envelope(
            _rgb_sample(digest="b" * 64, sim_tick=5, sequence=2),
            record_sequence=2,
            channel_sequence=2,
        )
    )
    with pytest.raises(RuntimeError, match="never declared by intrinsics"):
        translator.validate_terminal()


def test_reset_clears_declared_digests_and_allows_new_generation_calibration() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    translator(
        ObservationChannelGenerationBarrier(
            run_id="run-1",
            previous_generation=1,
            generation=2,
            channel_sequence=2,
            captured_monotonic_ns=2000,
            record_sequence=2,
            capture_sequence=2,
        )
    )
    changed_digest = "b" * 64
    translator(
        _envelope(
            _intrinsics_sample(
                digest=changed_digest,
                generation=2,
                calibration_change={"horizontal_fov_degrees": 45.0},
            ),
            record_sequence=3,
            channel_sequence=3,
        )
    )
    rgb = translator(
        _envelope(
            _rgb_sample(digest=changed_digest, generation=2),
            record_sequence=4,
            channel_sequence=4,
        )
    )
    assert rgb.capture.attributes["calibration_digest"] == changed_digest
    translator.validate_terminal()


def test_generation_change_without_a_barrier_fails_closed() -> None:
    plan = build_observation_capture_plan(
        _config(cameras=_camera_selection()),
        _manifest(_camera_descriptors()),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    with pytest.raises(RuntimeError, match="changed without a generation barrier"):
        translator(
            _envelope(
                _rgb_sample(generation=2),
                record_sequence=2,
                channel_sequence=2,
            )
        )


def test_two_cameras_resolve_same_tick_dynamic_digests_independently() -> None:
    wrist_digest = "d" * 64
    wrist_channels = {
        "rgb": _RGB.replace("overview", "wrist"),
        "intrinsics": _K.replace("overview", "wrist"),
        "translation": _T.replace("overview", "wrist"),
        "quaternion_xyzw": _Q.replace("overview", "wrist"),
    }
    cameras = _camera_selection()
    cameras["wrist"] = {
        **wrist_channels,
        "required": True,
        "every_n_samples": 1,
    }
    wrist_descriptors = tuple(
        {
            **descriptor,
            "key": str(descriptor["key"]).replace("overview", "wrist"),
            "entity_id": "sensors.wrist",
            "provenance": _calibration(digest=wrist_digest),
        }
        for descriptor in _camera_descriptors()
    )
    plan = build_observation_capture_plan(
        _config(cameras=cameras),
        _manifest((*_camera_descriptors(), *wrist_descriptors)),
    )
    translator = ObservationChannelTranslator(plan)
    translator(_envelope(_intrinsics_sample(), record_sequence=1, channel_sequence=1))
    wrist_k = replace(
        _intrinsics_sample(digest=wrist_digest),
        key=ObservationKey(wrist_channels["intrinsics"]),
        entity_id=EntityId("sensors.wrist"),
    )
    translator(_envelope(wrist_k, record_sequence=2, channel_sequence=2))

    overview_changed = "b" * 64
    wrist_changed = "e" * 64
    translator(
        _envelope(
            _rgb_sample(digest=overview_changed, sim_tick=5, sequence=2),
            record_sequence=3,
            channel_sequence=3,
        )
    )
    wrist_rgb = replace(
        _rgb_sample(digest=wrist_changed, sim_tick=5, sequence=2),
        key=ObservationKey(wrist_channels["rgb"]),
        entity_id=EntityId("sensors.wrist"),
    )
    translator(_envelope(wrist_rgb, record_sequence=4, channel_sequence=4))
    wrist_new_k = replace(
        _intrinsics_sample(
            digest=wrist_changed,
            values=((2.0, 0.0, 1.5), (0.0, 2.0, 1.0), (0.0, 0.0, 1.0)),
            sim_tick=5,
            sequence=2,
            calibration_change={"horizontal_fov_degrees": 45.0},
        ),
        key=ObservationKey(wrist_channels["intrinsics"]),
        entity_id=EntityId("sensors.wrist"),
    )
    translator(_envelope(wrist_new_k, record_sequence=5, channel_sequence=5))
    translator(
        _envelope(
            _intrinsics_sample(
                digest=overview_changed,
                values=((2.0, 0.0, 1.5), (0.0, 2.0, 1.0), (0.0, 0.0, 1.0)),
                sim_tick=5,
                sequence=2,
                calibration_change={"horizontal_fov_degrees": 45.0},
            ),
            record_sequence=6,
            channel_sequence=6,
        )
    )
    translator.validate_terminal()


def _opencv_calibration() -> dict[str, object]:
    return {
        **_calibration(),
        "projection_model": "opencv_pinhole",
        "distortion_model": "rational8",
        "distortion_parameters": [0.1, -0.2, 0.003, -0.004, 0.05, -0.06, 0.07, -0.08],
        "intrinsics": [2.0, 0.0, 1.2, 0.0, 2.3, 0.8, 0.0, 0.0, 1.0],
    }


def _opencv_descriptors():
    return tuple({**d, "provenance": _opencv_calibration()} for d in _camera_descriptors())


def test_opencv_rational8_records_full_calibration_without_reordering():
    from io import BytesIO

    from fastsim_recording_format import FSRReader, FSRWriter

    from fastsim_plugin_record.worker import _thaw_portable

    plan = build_observation_capture_plan(_config(cameras=_camera_selection()), _manifest(_opencv_descriptors()))
    translator = ObservationChannelTranslator(plan)
    calibration = _opencv_calibration()
    sample = _intrinsics_sample(
        values=((2.0, 0.0, 1.2), (0.0, 2.3, 0.8), (0.0, 0.0, 1.0)), calibration_change=calibration
    )
    emission = translator(_envelope(sample, record_sequence=1, channel_sequence=1))
    attrs = emission.capture.attributes
    assert attrs["calibration"]["distortion_parameters"] == tuple(calibration["distortion_parameters"])
    assert attrs["calibration"]["intrinsics"] == tuple(calibration["intrinsics"])
    # The existing format stores these facts verbatim; no container/schema revision is needed.
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "opencv-test", "backend": "isaaclab", "simulation_contract_sha256": "0" * 64})
    writer.define_schema("calibration/1", {"type": "object"})
    writer.define_stream(
        "camera.intrinsics",
        "calibration/1",
        required=True,
        media_type="application/octet-stream",
        payload_codec="float64-le",
    )
    writer.write_record(
        "camera.intrinsics",
        record_sequence=1,
        source_sequence=1,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        attributes=_thaw_portable(attrs),
        payload=struct.pack("<9d", *calibration["intrinsics"]),
    )
    writer.finalize(completion={"requested_outcome": "succeeded", "status": "succeeded"}, last_record_sequence=1)
    reader = FSRReader(BytesIO(port.getvalue()))
    metadata, payload = reader.read_record(reader.records()[0])
    assert metadata["attributes"]["calibration"]["distortion_parameters"] == calibration["distortion_parameters"]
    assert struct.unpack("<9d", payload) == tuple(calibration["intrinsics"])


@pytest.mark.parametrize(
    "change",
    [
        {"projection_model": "fisheye"},
        {"distortion_model": "none"},
        {"distortion_parameters": [0.0] * 5},
        {"distortion_parameters": [0.0] * 7 + [float("nan")]},
        {"distortion_parameters": [False] * 8},
        {"intrinsics": [0.0] * 9},
        {"intrinsics": [2.0, 0.1, 1.0, 0.0, 2.0, 1.0, 0.0, 0.0, 1.0]},
    ],
)
def test_opencv_calibration_rejects_unsupported_or_malformed_facts(change):
    values = tuple({**d, "provenance": {**_opencv_calibration(), **change}} for d in _camera_descriptors())
    with pytest.raises(ObservationChannelConfigurationError):
        build_observation_capture_plan(_config(cameras=_camera_selection()), _manifest(values))


def test_opencv_full_intrinsics_participates_in_cross_channel_identity():
    values = list(_opencv_descriptors())
    values[1]["provenance"] = {**_opencv_calibration(), "intrinsics": [3.0, 0.0, 1.2, 0.0, 2.3, 0.8, 0.0, 0.0, 1.0]}
    with pytest.raises(ObservationChannelConfigurationError, match="disagree on calibration fields"):
        build_observation_capture_plan(_config(cameras=_camera_selection()), _manifest(tuple(values)))


def test_opencv_intrinsics_payload_must_match_full_calibration():
    plan = build_observation_capture_plan(_config(cameras=_camera_selection()), _manifest(_opencv_descriptors()))
    sample = _intrinsics_sample(calibration_change=_opencv_calibration())
    with pytest.raises(RuntimeError, match="payload differs from calibration provenance"):
        ObservationChannelTranslator(plan)(_envelope(sample, record_sequence=1, channel_sequence=1))


def test_opencv_same_digest_cannot_silently_change_full_intrinsics():
    plan = build_observation_capture_plan(_config(cameras=_camera_selection()), _manifest(_opencv_descriptors()))
    translator = ObservationChannelTranslator(plan)
    sample = _intrinsics_sample(
        values=((2.0, 0.0, 1.2), (0.0, 2.3, 0.8), (0.0, 0.0, 1.0)), calibration_change=_opencv_calibration()
    )
    translator(_envelope(sample, record_sequence=1, channel_sequence=1))
    calibration = {**_opencv_calibration(), "intrinsics": [3.0, 0.0, 1.2, 0.0, 2.3, 0.8, 0.0, 0.0, 1.0]}
    changed = _intrinsics_sample(
        values=((3.0, 0.0, 1.2), (0.0, 2.3, 0.8), (0.0, 0.0, 1.0)),
        calibration_change=calibration,
        sim_tick=2,
        sequence=2,
    )
    with pytest.raises(RuntimeError, match="identifies different calibration facts"):
        translator(_envelope(changed, record_sequence=2, channel_sequence=2))
