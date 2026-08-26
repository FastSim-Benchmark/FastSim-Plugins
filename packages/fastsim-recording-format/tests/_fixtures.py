from __future__ import annotations

from io import BytesIO

from fastsim_recording_format import FSRReader, FSRWriter, GapRecord


def build_sample(*, integrity: str = "fast") -> bytes:
    port = BytesIO()
    writer = FSRWriter(port, integrity=integrity)
    writer.write_manifest(
        {
            "backend": "isaaclab",
            "run_id": "deterministic-run",
            "simulation_contract_sha256": "0" * 64,
        }
    )
    writer.define_schema(
        "joint-state/1",
        {
            "properties": {"dtype": {"const": "float32"}},
            "type": "object",
        },
    )
    writer.define_schema(
        "rgb/1",
        {
            "properties": {"shape": {"items": {"type": "integer"}, "type": "array"}},
            "type": "object",
        },
    )
    writer.define_stream(
        "control.applied",
        "joint-state/1",
        required=True,
        media_type="application/octet-stream",
        payload_codec="float32-le",
        attributes={"axes": ["panda_joint1", "panda_joint2"]},
    )
    writer.define_stream(
        "camera.overview.rgb",
        "rgb/1",
        required=False,
        media_type="image/rgb24",
        payload_codec="raw",
        attributes={"height": 2, "width": 2},
    )
    writer.write_record(
        "control.applied",
        record_sequence=1,
        source_sequence=1,
        generation=0,
        tick=0,
        sim_time_s=0.0,
        attributes={"units": "rad"},
        payload=b"joint-0",
    )
    writer.write_record(
        "camera.overview.rgb",
        record_sequence=2,
        source_sequence=1,
        generation=0,
        tick=0,
        sim_time_s=0.0,
        attributes={"shape": [2, 2, 3]},
        payload=bytes(range(12)),
    )
    writer.write_gap(
        GapRecord(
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
    )
    writer.write_record(
        "control.applied",
        record_sequence=5,
        source_sequence=2,
        generation=0,
        tick=2,
        sim_time_s=2.0 / 60.0,
        payload=b"joint-2",
    )
    writer.write_record(
        "control.applied",
        record_sequence=6,
        source_sequence=3,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        payload=b"joint-reset",
    )
    writer.write_record(
        "camera.overview.rgb",
        record_sequence=7,
        source_sequence=4,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        attributes={"shape": [2, 2, 3]},
        payload=bytes(reversed(range(12))),
    )
    writer.finalize(
        completion={"requested_outcome": "succeeded", "status": "succeeded"},
        last_record_sequence=7,
        primary_integrity="degraded",
        command_replayable=True,
    )
    return port.getvalue()


def read_sample(data: bytes | None = None, *, integrity: str = "fast") -> FSRReader:
    return FSRReader(BytesIO(build_sample(integrity=integrity) if data is None else data))
