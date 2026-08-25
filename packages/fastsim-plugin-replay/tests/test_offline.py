from __future__ import annotations

import io
from pathlib import Path

import pytest
from _replay_fixtures import write_recording
from fastsim_recording_format import FSRReader

from fastsim_plugin_replay import NumericFrame, ReplayCodecError, ReplayInputError, ReplayReader, RGBFrame
from fastsim_plugin_replay.codecs import decode_payload


def test_full_validation_then_seek_and_category_facades(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        assert reader.footer.command_replayable is True
        first = reader.seek("control.authored", generation=1, tick=1, mode="exact")
        second = reader.seek("control.authored", generation=1, sim_time_s=0.5, mode="at_or_after")
        assert first is not None and first.ref.tick == 1
        assert second is not None and second.ref.tick == 10
        assert len(tuple(reader.iter_observations())) == 2
        assert len(tuple(reader.iter_events())) == 1
        media = tuple(reader.iter_media())
        assert len(media) == 1
        assert isinstance(media[0].decoded, RGBFrame)
        assert media[0].decoded.pixels_rgb24 == bytes(range(18))
        calibration = reader.seek("cameras.overview.intrinsics", generation=1, tick=1)
        assert calibration is not None and isinstance(calibration.decoded, NumericFrame)
        assert calibration.decoded.shape == (3, 3)
        assert calibration.decoded.values[-1] == 8.0


def test_reader_close_is_idempotent_and_use_after_close_fails(tmp_path: Path) -> None:
    reader = ReplayReader.open(write_recording(tmp_path / "source.fsr"))
    reader.close()
    reader.close()
    with pytest.raises(ReplayInputError, match="closed"):
        _ = reader.streams


def test_corrupt_input_fails_before_any_record_is_exposed(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    data = bytearray(path.read_bytes())
    data[-80] ^= 0x01
    path.write_bytes(data)
    with pytest.raises(ReplayInputError, match="complete format and integrity"):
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
