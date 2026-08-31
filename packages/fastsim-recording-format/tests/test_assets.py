from __future__ import annotations

from io import BytesIO

import pytest

from fastsim_recording_format import FSRReader, FSRStateError, FSRWriter


@pytest.mark.parametrize("integrity", ("structural", "fast", "strong"))
def test_embedded_asset_roundtrip_is_independent_of_record_sequence(integrity: str) -> None:
    port = BytesIO()
    writer = FSRWriter(port, integrity=integrity)
    writer.write_manifest({"run_id": "geometry"})
    writer.write_asset(
        "scene.geometry.index",
        media_type="application/vnd.fastsim.scene-geometry+json",
        payload_codec="fastsim-portable-json-v1",
        attributes={"kind": "scene.geometry.index"},
        payload=b'{"schema":"fastsim-scene-geometry/1"}',
    )
    writer.define_schema("state/1", {"type": "object"})
    writer.define_stream("state", "state/1", required=True)
    writer.write_record(
        "state",
        record_sequence=1,
        source_sequence=1,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        payload=b"state",
    )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=1)

    reader = FSRReader(port)
    assert tuple(reader.assets) == ("scene.geometry.index",)
    ref = reader.assets["scene.geometry.index"]
    assert ref.media_type == "application/vnd.fastsim.scene-geometry+json"
    metadata, payload = reader.read_asset("scene.geometry.index")
    assert metadata["attributes"] == {"kind": "scene.geometry.index"}
    assert payload == b'{"schema":"fastsim-scene-geometry/1"}'
    assert reader.records()[0].record_sequence == 1


def test_asset_must_precede_ordered_records() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "geometry"})
    writer.define_schema("state/1", {})
    writer.define_stream("state", "state/1", required=True)
    writer.write_record(
        "state",
        record_sequence=1,
        source_sequence=1,
        generation=1,
        tick=0,
        sim_time_s=0.0,
    )
    with pytest.raises(FSRStateError, match="before the first ordered record"):
        writer.write_asset("late")
