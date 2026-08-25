from __future__ import annotations

from io import BytesIO

import pytest
from _fixtures import build_sample, read_sample

from fastsim_recording_format import (
    FORMAT_SCHEMA,
    FSRLimits,
    FSRReader,
    FSRStateError,
    FSRWriter,
    GapRecord,
)
from fastsim_recording_format._canonical import encode_canonical


def test_output_is_byte_identical_for_identical_inputs() -> None:
    first = build_sample()
    second = build_sample()

    assert first == second
    assert len(first) > 1024


def test_fsr_cjson_v1_golden_vector_is_byte_exact() -> None:
    value = {
        "z": 1.0,
        "unicode": {"😀": "雪", "é": "line\nbreak"},
        "tiny": 1e-7,
        "negzero": -0.0,
        "integer": 1_000_000,
    }

    assert encode_canonical(value, limits=FSRLimits()) == (
        b'{"integer":1000000,"negzero":-0.0,"tiny":1e-07,'
        b'"unicode":{"\xc3\xa9":"line\\nbreak","\xf0\x9f\x98\x80":"\xe9\x9b\xaa"},"z":1.0}'
    )


def test_roundtrip_exposes_content_only_after_full_validation() -> None:
    reader = read_sample()

    assert reader.manifest["run_id"] == "deterministic-run"
    assert set(reader.schemas) == {"joint-state/1", "rgb/1"}
    assert set(reader.streams) == {"control.applied", "camera.overview.rgb"}
    assert reader.footer.format == FORMAT_SCHEMA
    assert reader.footer.primary_integrity == "degraded"
    assert reader.footer.command_replayable is True
    assert reader.footer.last_record_sequence == 7
    assert reader.footer.data_record_count == 5
    assert reader.footer.gap_count == 1
    assert [record.record_sequence for record in reader.records()] == [1, 2, 5, 6, 7]
    assert [record.record_sequence for record in reader.records(include_gaps=True)] == [1, 2, 3, 5, 6, 7]


def test_read_payload_metadata_and_gap() -> None:
    reader = read_sample()
    first = reader.records("control.applied")[0]

    metadata, payload = reader.read_record(first)
    assert metadata["attributes"] == {"units": "rad"}
    assert payload == b"joint-0"
    gap = reader.read_gap(reader.gaps("camera.overview.rgb")[0])
    assert gap == GapRecord(
        stream_id="camera.overview.rgb",
        reason="drop_oldest",
        first_record_sequence=3,
        last_record_sequence=4,
        first_source_sequence=2,
        last_source_sequence=3,
        generation=0,
        first_tick=1,
        last_tick=2,
        item_count=2,
        byte_count=24,
    )


@pytest.mark.parametrize("mode", ["exact", "at_or_after", "at_or_before"])
def test_seek_by_generation_tick_and_time(mode: str) -> None:
    reader = read_sample()

    by_tick = reader.seek("control.applied", generation=0, tick=2, mode=mode)  # type: ignore[arg-type]
    by_time = reader.seek("control.applied", generation=0, sim_time_s=2.0 / 60.0, mode=mode)  # type: ignore[arg-type]
    assert by_tick is not None and by_tick.record_sequence == 5
    assert by_time is not None and by_time.record_sequence == 5


def test_seek_modes_handle_missing_keys_and_generation_barrier() -> None:
    reader = read_sample()

    assert reader.seek("control.applied", generation=0, tick=1, mode="exact") is None
    assert reader.seek("control.applied", generation=0, tick=1, mode="at_or_after").record_sequence == 5  # type: ignore[union-attr]
    assert reader.seek("control.applied", generation=0, tick=1, mode="at_or_before").record_sequence == 1  # type: ignore[union-attr]
    assert reader.seek("control.applied", generation=1, mode="exact").record_sequence == 6  # type: ignore[union-attr]
    assert reader.seek("control.applied", generation=2, mode="at_or_after") is None
    selected = reader.iter_records("control.applied", start_generation=0, start_tick=2)
    assert [record.record_sequence for record in selected] == [5, 6]


def test_seek_requires_generation_for_resettable_clocks() -> None:
    reader = read_sample()

    with pytest.raises(ValueError, match="generation is required"):
        reader.seek("control.applied", tick=0)
    with pytest.raises(ValueError, match="mutually exclusive"):
        reader.seek("control.applied", generation=0, tick=0, sim_time_s=0.0)


def test_writer_rejects_unexplained_sequence_holes_and_bad_cut() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"status": "test"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)

    with pytest.raises(Exception, match="next global sequence"):
        writer.write_record(
            "samples",
            record_sequence=2,
            source_sequence=1,
            generation=0,
            tick=0,
            sim_time_s=0.0,
        )
    with pytest.raises(Exception, match="semantic cut"):
        writer.finalize(completion={"status": "succeeded"}, last_record_sequence=1)


def test_writer_and_reader_do_not_close_caller_ports() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"status": "empty"})
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=0)
    reader = FSRReader(port)

    assert not port.closed
    assert reader.records() == ()
    with pytest.raises(FSRStateError, match="already been finalized"):
        writer.write_manifest({"second": True})


def test_record_reference_cannot_cross_readers() -> None:
    data = build_sample()
    first = FSRReader(BytesIO(data))
    second = FSRReader(BytesIO(data))

    with pytest.raises(FSRStateError, match="different FSRReader"):
        second.read_payload(first.records()[0])


def test_returned_manifest_streams_and_footer_are_defensive_copies() -> None:
    reader = read_sample()
    manifest = reader.manifest
    manifest["run_id"] = "mutated"
    streams = reader.streams
    streams["control.applied"].attributes["axes"].append("bad")  # type: ignore[attr-defined]
    footer = reader.footer
    footer.completion["status"] = "mutated"  # type: ignore[index]

    assert reader.manifest["run_id"] == "deterministic-run"
    assert reader.streams["control.applied"].attributes["axes"] == ["panda_joint1", "panda_joint2"]
    assert reader.footer.completion["status"] == "succeeded"
