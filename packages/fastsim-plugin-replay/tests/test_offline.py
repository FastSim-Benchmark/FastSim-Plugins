from __future__ import annotations

import hashlib
import io
from pathlib import Path

import pytest
from _replay_fixtures import write_recording
from fastsim_recording_format import FSRReader
from fastsim_recording_format import RGBFrame as FSRRGBFrame

from fastsim_plugin_replay import NumericFrame, ReplayCodecError, ReplayInputError, ReplayReader, RGBFrame
from fastsim_plugin_replay.codecs import decode_payload


def test_structural_validation_then_seek_and_category_facades(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        assert reader.file_sha256 == hashlib.sha256(path.read_bytes()).hexdigest()
        assert reader.footer.command_replayable is True
        first = reader.seek("control.authored", generation=1, tick=1, mode="exact")
        second = reader.seek("control.authored", generation=1, sim_time_s=0.5, mode="at_or_after")
        assert first is not None and first.ref.tick == 1
        assert second is not None and second.ref.tick == 10
        assert len(tuple(reader.iter_observations())) == 4
        assert len(tuple(reader.iter_events())) == 1
        media = tuple(reader.iter_media())
        assert len(media) == 1
        assert isinstance(media[0].decoded, RGBFrame)
        assert media[0].decoded.pixels_rgb24 == bytes(range(18))
        calibration = reader.seek("cameras.overview.intrinsics", generation=1, tick=1)
        assert calibration is not None and isinstance(calibration.decoded, NumericFrame)
        assert calibration.decoded.shape == (3, 3)
        assert calibration.decoded.values[-1] == 8.0
        assert calibration.stream.attributes["calibration_digest"] == "c" * 64
        assert calibration.metadata["attributes"]["calibration_declaration"] is True
        profile = calibration.metadata["attributes"]["calibration"]
        assert profile["calibration_digest"] == "c" * 64
        assert profile["width_px"] == 3
        assert profile["height_px"] == 2
        translation = reader.seek("cameras.overview.extrinsics.translation", generation=1, tick=1)
        assert translation is not None and isinstance(translation.decoded, NumericFrame)
        assert translation.decoded.shape == (3,)
        assert translation.decoded.values == pytest.approx((0.1, 0.2, 0.3))
        quaternion = reader.seek("cameras.overview.extrinsics.quaternion_xyzw", generation=1, tick=1)
        assert quaternion is not None and isinstance(quaternion.decoded, NumericFrame)
        assert quaternion.decoded.shape == (4,)
        assert quaternion.decoded.values == (0.0, 0.0, 0.0, 1.0)


def test_dynamic_calibration_profile_is_read_from_record_metadata_not_stream_defaults(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "dynamic-calibration.fsr", dynamic_calibration=True)
    with ReplayReader.open(path) as reader:
        intrinsics = reader.seek("cameras.overview.intrinsics", generation=2, tick=0, mode="exact")
        rgb = reader.seek("cameras.overview.rgb", generation=2, tick=0, mode="exact")
        assert intrinsics is not None and rgb is not None
        initial_digest = intrinsics.stream.attributes["calibration_digest"]
        attributes = intrinsics.metadata["attributes"]
        profile = attributes["calibration"]
        assert initial_digest == "c" * 64
        assert attributes["calibration_declaration"] is True
        assert attributes["calibration_digest"] == profile["calibration_digest"] == "d" * 64
        assert profile["horizontal_fov_degrees"] == 60.0
        assert rgb.metadata["generation"] == intrinsics.metadata["generation"] == 2
        assert rgb.metadata["attributes"]["calibration_digest"] == profile["calibration_digest"]
        assert isinstance(intrinsics.decoded, NumericFrame)
        assert intrinsics.decoded.values == tuple(float(value) for value in range(10, 19))


@pytest.mark.parametrize("codec", ["rgb24-srgb", "jpeg-rgb24-srgb", "png-rgb24-srgb"])
def test_legacy_and_record_034_camera_codecs_share_the_canonical_rgb_frame(tmp_path: Path, codec: str) -> None:
    path = write_recording(tmp_path / f"{codec}.fsr", camera_codec=codec)

    with ReplayReader.open(path) as reader:
        records = tuple(reader.iter_media())

    assert len(records) == 1
    frame = records[0].decoded
    assert RGBFrame is FSRRGBFrame
    assert isinstance(frame, RGBFrame)
    assert (frame.width, frame.height, len(frame.pixels_rgb24)) == (3, 2, 18)
    if codec == "jpeg-rgb24-srgb":
        assert records[0].payload.startswith(b"\xff\xd8\xff")
    else:
        assert frame.pixels_rgb24 == bytes(range(18))


def test_reader_close_is_idempotent_and_use_after_close_fails(tmp_path: Path) -> None:
    reader = ReplayReader.open(write_recording(tmp_path / "source.fsr"))
    reader.close()
    reader.close()
    with pytest.raises(ReplayInputError, match="closed"):
        _ = reader.streams
    with pytest.raises(ReplayInputError, match="closed"):
        _ = reader.file_sha256


def test_pinned_open_reuses_the_fully_validated_file_digest(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "pinned.fsr")
    expected = hashlib.sha256(path.read_bytes()).hexdigest()

    with ReplayReader.open(path, expected_sha256=expected) as reader:
        assert reader.file_sha256 == expected

    with pytest.raises(ReplayInputError, match="compiled artifact digest"):
        ReplayReader.open(path, expected_sha256="0" * 64)


def test_structural_open_does_not_request_whole_file_sha_without_an_explicit_pin(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    path = write_recording(tmp_path / "structural.fsr", integrity="structural")
    expected = hashlib.sha256(path.read_bytes()).hexdigest()
    getter = FSRReader.file_sha256.fget
    assert getter is not None
    calls = 0

    def tracked_file_sha256(reader: FSRReader) -> str:
        nonlocal calls
        calls += 1
        return getter(reader)

    monkeypatch.setattr(FSRReader, "file_sha256", property(tracked_file_sha256))
    with ReplayReader.open(path):
        pass
    assert calls == 0

    with ReplayReader.open(path, expected_sha256=expected):
        pass
    assert calls == 1


@pytest.mark.parametrize(
    ("integrity", "binary_version"),
    [("strong", (1, 0)), ("fast", (1, 1)), ("structural", (1, 2))],
)
def test_all_released_binary_profiles_remain_readable(
    tmp_path: Path,
    integrity: str,
    binary_version: tuple[int, int],
) -> None:
    path = write_recording(tmp_path / f"{integrity}.fsr", integrity=integrity)

    with ReplayReader.open(path) as reader:
        assert reader.footer.binary_version == binary_version
        assert len(tuple(reader.iter_observations())) == 4


def test_corrupt_input_fails_before_any_record_is_exposed(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    data = bytearray(path.read_bytes())
    data[-80] ^= 0x01
    path.write_bytes(data)
    with pytest.raises(ReplayInputError, match="format, structure, or selected digest-profile"):
        ReplayReader.open(path)


def test_explicit_binary_port_remains_caller_owned(tmp_path: Path) -> None:
    payload = write_recording(tmp_path / "source.fsr").read_bytes()
    port = io.BytesIO(payload)
    reader = ReplayReader(port)
    reader.close()
    assert port.closed is False
    assert isinstance(FSRReader(io.BytesIO(payload)), FSRReader)


def test_unknown_codec_and_raw_rgb_fail_closed(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        stream = next(item for item in reader.streams if item.stream_id == "cameras.overview.rgb")
        from dataclasses import replace

        with pytest.raises(ReplayCodecError, match="unsupported"):
            decode_payload(replace(stream, payload_codec="vendor-unknown"), b"")
        with pytest.raises(ReplayCodecError, match="explicit"):
            decode_payload(replace(stream, payload_codec="raw"), b"")
