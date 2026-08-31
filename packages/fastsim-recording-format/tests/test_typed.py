from __future__ import annotations

import builtins
import math
import struct
import zlib
from dataclasses import replace
from io import BytesIO

import pytest
from PIL import Image

from fastsim_recording_format import (
    DecodedRecord,
    FSRCodecError,
    FSRLimitError,
    FSRReader,
    FSRRenderStateFrame,
    FSRTypedReader,
    FSRWriter,
    NumericFrame,
    RGBFrame,
    StreamDefinition,
    classify_stream,
    decode_payload,
    encode_render_state_payload,
)


class _CountingPort(BytesIO):
    def __init__(self, value: bytes) -> None:
        super().__init__(value)
        self.read_count = 0
        self.seek_count = 0

    def read(self, size: int = -1, /) -> bytes:
        self.read_count += 1
        return super().read(size)

    def seek(self, offset: int, whence: int = 0, /) -> int:
        self.seek_count += 1
        return super().seek(offset, whence)


def _typed_sample() -> bytes:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "typed", "labels": ["offline"]})
    for schema in (
        "fastsim-observation/1",
        "fastsim-plugin-event-envelope/1",
        "sensor.camera.rgb/1",
        "sensor.camera.intrinsics/1",
        "vendor.opaque/1",
    ):
        writer.define_schema(schema, {"schema": schema})
    writer.define_stream(
        "observations.joints",
        "fastsim-observation/1",
        required=True,
        media_type="application/json",
        payload_codec="fastsim-observation-json-v1",
        attributes={"kind": "observation"},
    )
    writer.define_stream(
        "events.plugins",
        "fastsim-plugin-event-envelope/1",
        required=False,
        media_type="application/json",
        payload_codec="fastsim-json-v1",
        attributes={"kind": "event"},
    )
    writer.define_stream(
        "cameras.overview.rgb",
        "sensor.camera.rgb/1",
        required=False,
        media_type="image/rgb",
        payload_codec="rgb24-srgb",
        attributes={"color_space": "srgb", "dtype": "uint8", "kind": "media", "layout": "HWC", "shape": [2, 3, 3]},
    )
    writer.define_stream(
        "cameras.overview.intrinsics",
        "sensor.camera.intrinsics/1",
        required=False,
        media_type="application/octet-stream",
        payload_codec="float64-le",
        attributes={"dtype": "float64", "kind": "calibration", "shape": [3, 3]},
    )
    writer.define_stream(
        "vendor.opaque",
        "vendor.opaque/1",
        required=False,
        media_type="application/octet-stream",
        payload_codec="raw",
    )
    records = (
        ("observations.joints", 1, 1, 0.1, b'{"robot":{"joints":[0.1,0.2]}}', {"entity": "robot"}),
        ("events.plugins", 2, 2, 0.2, b'{"event":"ready"}', None),
        ("cameras.overview.rgb", 3, 3, 0.3, bytes(range(18)), None),
        (
            "cameras.overview.intrinsics",
            4,
            4,
            0.4,
            struct.pack("<9d", *(float(value) for value in range(9))),
            None,
        ),
        ("vendor.opaque", 5, 5, 0.5, b"opaque", None),
        ("observations.joints", 6, 10, 1.0, b'{"robot":{"joints":[0.3,0.4]}}', None),
    )
    source_sequences: dict[str, int] = {}
    for stream_id, record_sequence, tick, sim_time_s, payload, attributes in records:
        source_sequences[stream_id] = source_sequences.get(stream_id, 0) + 1
        writer.write_record(
            stream_id,
            record_sequence=record_sequence,
            source_sequence=source_sequences[stream_id],
            generation=1,
            tick=tick,
            sim_time_s=sim_time_s,
            attributes=attributes,
            payload=payload,
        )
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=6)
    return port.getvalue()


def _stream(codec: str, schema: str = "vendor.sample/1", **attributes: object) -> StreamDefinition:
    return StreamDefinition(
        stream_id="sample",
        record_schema_id=schema,
        required=False,
        media_type="application/octet-stream",
        payload_codec=codec,
        attributes=attributes,
    )


def _compressed_rgb(image_format: str, pixels: bytes = bytes(range(18))) -> bytes:
    output = BytesIO()
    image = Image.frombytes("RGB", (3, 2), pixels)
    try:
        image.save(output, format=image_format, quality=92, subsampling=0)
    finally:
        image.close()
    return output.getvalue()


def test_borrowed_typed_reader_constructs_without_io_or_second_validation() -> None:
    port = _CountingPort(_typed_sample())
    reader = FSRReader(port)
    counts_after_validation = (port.read_count, port.seek_count)

    typed = FSRTypedReader.from_validated_reader(reader)

    assert (port.read_count, port.seek_count) == counts_after_validation
    record = typed.read(reader.records("observations.joints")[0])
    assert isinstance(record, DecodedRecord)
    assert record.decoded["robot"]["joints"] == (0.1, 0.2)  # type: ignore[index]
    assert port.read_count > counts_after_validation[0]
    assert port.closed is False


def test_typed_seek_iteration_categories_and_immutable_metadata() -> None:
    reader = FSRReader(BytesIO(_typed_sample()))
    typed = FSRTypedReader.from_validated_reader(reader)

    by_tick = typed.seek("observations.joints", generation=1, tick=10, mode="exact")
    by_time = typed.seek("observations.joints", generation=1, sim_time_s=0.5, mode="at_or_after")
    assert by_tick is not None and by_tick.ref.record_sequence == 6
    assert by_time is not None and by_time.ref.record_sequence == 6
    assert [record.ref.record_sequence for record in typed.iter_records("observations.joints")] == [1, 6]
    assert [record.ref.record_sequence for record in typed.iter_observations()] == [1, 4, 6]
    assert [record.ref.record_sequence for record in typed.iter_events()] == [2]
    media = tuple(typed.iter_media())
    assert len(media) == 1 and isinstance(media[0].decoded, RGBFrame)
    assert media[0].decoded.pixels_rgb24 == bytes(range(18))
    calibration = typed.seek("cameras.overview.intrinsics", generation=1, tick=4, mode="exact")
    assert calibration is not None and isinstance(calibration.decoded, NumericFrame)
    assert calibration.decoded.shape == (3, 3)
    assert calibration.decoded.values[-1] == 8.0
    with pytest.raises(TypeError):
        typed.manifest["run_id"] = "mutated"  # type: ignore[index]
    first = typed.seek("observations.joints", generation=1, tick=1, mode="exact")
    assert first is not None
    with pytest.raises(TypeError):
        first.metadata["tick"] = 99  # type: ignore[index]


def test_stream_classification_prefers_explicit_kind_then_safe_conventions() -> None:
    assert classify_stream(_stream("raw", kind="control.applied")) == "control.applied"
    assert classify_stream(_stream("raw", schema="fastsim-control/1")) == "control.authored"
    assert classify_stream(_stream("rgb24-srgb", schema="sensor.camera.rgb/1")) == "media"
    assert classify_stream(_stream("float64-le", schema="sensor.camera.intrinsics/1")) == "calibration"
    assert classify_stream(_stream("fastsim-json-v1", schema="fastsim-plugin-event/1")) == "event"
    assert classify_stream(_stream("raw")) == "unknown"


def test_json_codec_is_bounded_immutable_and_rejects_ambiguous_values() -> None:
    stream = _stream("fastsim-json-v1")
    decoded = decode_payload(stream, b'{"a":[1,2.5,true,null]}')
    assert decoded["a"] == (1, 2.5, True, None)  # type: ignore[index]
    with pytest.raises(TypeError):
        decoded["a"] = ()  # type: ignore[index]
    with pytest.raises(FSRCodecError, match="duplicate key"):
        decode_payload(stream, b'{"a":1,"a":2}')
    with pytest.raises(FSRCodecError, match="non-finite"):
        decode_payload(stream, b'{"a":NaN}')
    with pytest.raises(FSRCodecError, match="valid UTF-8"):
        decode_payload(stream, b'"\xff"')
    with pytest.raises(FSRLimitError, match="depth"):
        decode_payload(stream, b"[[[0]]]", max_json_depth=2)
    with pytest.raises(FSRLimitError, match="nodes"):
        decode_payload(stream, b"[1,2,3]", max_json_nodes=3)
    with pytest.raises(FSRCodecError, match="hard length"):
        decode_payload(stream, ("1" * 1025).encode())


def test_rgb_float64_raw_and_unknown_codecs_fail_closed() -> None:
    rgb_stream = _stream(
        "rgb24-srgb",
        schema="sensor.camera.rgb/1",
        shape=[2, 3, 3],
        dtype="uint8",
        layout="HWC",
        color_space="srgb",
    )
    rgb = decode_payload(rgb_stream, bytes(range(18)))
    assert rgb == RGBFrame(width=3, height=2, pixels_rgb24=bytes(range(18)))
    with pytest.raises(FSRCodecError, match="expected 18"):
        decode_payload(rgb_stream, b"short")
    with pytest.raises(FSRCodecError, match="dtype"):
        decode_payload(replace(rgb_stream, attributes={**rgb_stream.attributes, "dtype": "float32"}), bytes(18))
    with pytest.raises(FSRCodecError, match="layout"):
        decode_payload(replace(rgb_stream, attributes={**rgb_stream.attributes, "layout": "CHW"}), bytes(18))

    numeric_stream = _stream("float64-le", schema="sensor.camera.intrinsics/1", shape=[2], dtype="float64")
    assert decode_payload(numeric_stream, struct.pack("<2d", 1.0, 2.0)) == NumericFrame(
        shape=(2,), dtype="float64", values=(1.0, 2.0)
    )
    with pytest.raises(FSRCodecError, match="expected 16"):
        decode_payload(numeric_stream, b"short")
    with pytest.raises(FSRCodecError, match="non-finite"):
        decode_payload(numeric_stream, struct.pack("<2d", 1.0, math.inf))
    with pytest.raises(FSRCodecError, match="overflows"):
        decode_payload(replace(numeric_stream, attributes={"shape": [1 << 62, 4], "dtype": "float64"}), b"")

    assert decode_payload(_stream("raw"), b"opaque") == b"opaque"
    from types import SimpleNamespace

    render_state = SimpleNamespace(
        articulations=(
            SimpleNamespace(
                entity_id="robots.robot",
                joint_names=("joint",),
                joint_positions=(0.25,),
                joint_velocities=(0.5,),
                joint_position_units=("rad",),
                joint_velocity_units=("rad/s",),
                root_position_m=None,
                root_orientation_xyzw=None,
                root_linear_velocity_m_s=None,
                root_angular_velocity_rad_s=None,
            ),
        ),
        rigids=(),
        particle_fluids=(),
    )
    compressed_state = encode_render_state_payload(render_state)
    decoded_state = decode_payload(_stream("fastsim-render-state-zlib-f32-v1"), compressed_state)
    assert isinstance(decoded_state, FSRRenderStateFrame)
    assert decoded_state.articulations[0].joint_positions == (0.25,)
    assert decoded_state.articulations[0].joint_velocities == (0.5,)
    with pytest.raises(FSRCodecError, match="trailing data"):
        decode_payload(_stream("fastsim-render-state-zlib-f32-v1"), compressed_state + compressed_state)
    with pytest.raises(FSRCodecError, match="explicit supported codec"):
        decode_payload(replace(rgb_stream, payload_codec="raw"), b"")
    with pytest.raises(FSRCodecError, match="unsupported"):
        decode_payload(_stream("vendor-unknown"), b"")
    with pytest.raises(TypeError, match="exact bytes"):
        decode_payload(_stream("raw"), bytearray())  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("codec", "image_format"),
    [("jpeg-rgb24-srgb", "JPEG"), ("png-rgb24-srgb", "PNG")],
)
def test_compressed_rgb_codecs_decode_to_declared_rgb_frame(codec: str, image_format: str) -> None:
    stream = _stream(
        codec,
        schema="sensor.camera.rgb/1",
        shape=[2, 3, 3],
        dtype="uint8",
        layout="HWC",
        color_space="srgb",
    )
    decoded = decode_payload(stream, _compressed_rgb(image_format))
    assert isinstance(decoded, RGBFrame)
    assert (decoded.width, decoded.height, len(decoded.pixels_rgb24)) == (3, 2, 18)
    if image_format == "PNG":
        assert decoded.pixels_rgb24 == bytes(range(18))


def test_render_state_codec_bounds_decompression_before_full_allocation(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from fastsim_recording_format import render_state

    monkeypatch.setattr(render_state, "MAX_RENDER_STATE_BYTES", 8)
    stream = _stream("fastsim-render-state-zlib-f32-v1")
    with pytest.raises(FSRLimitError, match="exceeds 8 bytes"):
        decode_payload(stream, zlib.compress(b"123456789", level=1))


def test_render_state_codec_retains_a_26k_particle_f32_buffer_compactly() -> None:
    from types import SimpleNamespace

    positions = b"\x00" * (26_000 * 3 * 4)
    frame = SimpleNamespace(
        articulations=(),
        rigids=(),
        particle_fluids=(
            SimpleNamespace(
                entity_id="fluids.water",
                particle_count=26_000,
                positions_f32le=positions,
            ),
        ),
    )
    encoded = encode_render_state_payload(frame)
    decoded = decode_payload(_stream("fastsim-render-state-zlib-f32-v1"), encoded)

    assert len(encoded) < len(positions) // 10
    assert isinstance(decoded, FSRRenderStateFrame)
    assert decoded.particle_fluids[0].positions_f32le == positions


def test_render_state_codec_roundtrips_optional_geometry_transforms_without_mesh_buffers() -> None:
    from types import SimpleNamespace

    frame = SimpleNamespace(articulations=(), rigids=(), particle_fluids=())
    geometry = SimpleNamespace(
        run_id="run-geometry",
        generation=1,
        sim_tick=12,
        sim_time_s=0.2,
        sequence=7,
        transform_revision=4,
        world_frame_id="world",
        transforms=(
            SimpleNamespace(
                geometry_id="geometry.box",
                world_pose=SimpleNamespace(xyz_m=(1.0, 2.0, 3.0), quat_xyzw=(0.0, 0.0, 0.0, 1.0)),
            ),
        ),
    )
    encoded = encode_render_state_payload(SimpleNamespace(frame=frame, geometry_transforms=geometry))
    decoded = decode_payload(_stream("fastsim-render-state-zlib-f32-v1"), encoded)

    assert isinstance(decoded, FSRRenderStateFrame)
    assert decoded.geometry_transforms is not None
    assert decoded.geometry_transforms.sim_tick == 12
    assert decoded.geometry_transforms.transforms[0].position_m == (1.0, 2.0, 3.0)


def test_compressed_rgb_rejects_wrong_container_dimensions_and_mode() -> None:
    stream = _stream(
        "jpeg-rgb24-srgb",
        schema="sensor.camera.rgb/1",
        shape=[2, 3, 3],
        dtype="uint8",
        layout="HWC",
        color_space="srgb",
    )
    with pytest.raises(FSRCodecError, match="received PNG"):
        decode_payload(stream, _compressed_rgb("PNG"))
    with pytest.raises(FSRCodecError, match="dimensions"):
        decode_payload(replace(stream, attributes={**stream.attributes, "shape": [1, 6, 3]}), _compressed_rgb("JPEG"))

    output = BytesIO()
    image = Image.new("L", (3, 2), 0)
    try:
        image.save(output, format="PNG")
    finally:
        image.close()
    with pytest.raises(FSRCodecError, match="mode must be RGB"):
        decode_payload(replace(stream, payload_codec="png-rgb24-srgb"), output.getvalue())


def test_compressed_rgb_without_image_extra_has_actionable_error(monkeypatch: pytest.MonkeyPatch) -> None:
    stream = _stream(
        "jpeg-rgb24-srgb",
        schema="sensor.camera.rgb/1",
        shape=[2, 3, 3],
        dtype="uint8",
        layout="HWC",
        color_space="srgb",
    )
    payload = _compressed_rgb("JPEG")
    real_import = builtins.__import__

    def import_without_pillow(name, *args, **kwargs):
        if name == "PIL" or name.startswith("PIL."):
            raise ImportError("Pillow intentionally unavailable")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", import_without_pillow)
    with pytest.raises(FSRCodecError, match=r"fastsim-recording-format\[images\]"):
        decode_payload(stream, payload)


def test_typed_reader_rejects_non_reader_inputs() -> None:
    with pytest.raises(TypeError, match="FSRReader"):
        FSRTypedReader.from_validated_reader(object())  # type: ignore[arg-type]
