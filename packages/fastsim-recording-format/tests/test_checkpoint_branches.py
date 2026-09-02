from __future__ import annotations

import json
from io import BytesIO

import pytest

from fastsim_recording_format import FSRReader, FSRWriter, resolve_terminal_branch


def _json(value: object) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def test_terminal_branch_removes_failed_attempts_and_retimes_success() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "source", "schema": "test"})
    writer.define_schema("lifecycle", {"schema": "lifecycle"})
    writer.define_schema("state", {"schema": "state"})
    writer.define_stream(
        "run.lifecycle",
        "lifecycle",
        required=True,
        media_type="application/json",
        payload_codec="fastsim-portable-json-v1",
        attributes={"kind": "run.lifecycle"},
    )
    writer.define_stream(
        "state",
        "state",
        required=True,
        media_type="application/json",
        payload_codec="fastsim-portable-json-v1",
    )

    def record(sequence: int, stream: str, source: int, tick: int, payload: object) -> None:
        writer.write_record(
            stream,
            record_sequence=sequence,
            source_sequence=source,
            generation=1,
            tick=tick,
            sim_time_s=tick / 10.0,
            payload=_json(payload),
        )

    record(1, "state", 1, 1, {"phase": "pick"})
    record(
        2,
        "run.lifecycle",
        1,
        1,
        {
            "event_kind": "checkpoint_created",
            "details": {
                "checkpoint_id": "before-place",
                "source_tick": 1,
                "source_sim_time_s": 0.1,
            },
        },
    )
    record(3, "state", 2, 2, {"phase": "failed-place-1"})
    record(
        4,
        "run.lifecycle",
        2,
        3,
        {
            "event_kind": "checkpoint_restored",
            "details": {
                "checkpoint_id": "before-place",
                "checkpoint_capture_record_sequence": 2,
                "external_root": False,
            },
        },
    )
    record(5, "state", 3, 4, {"phase": "failed-place-2"})
    record(
        6,
        "run.lifecycle",
        3,
        5,
        {
            "event_kind": "checkpoint_restored",
            "details": {
                "checkpoint_id": "before-place",
                "checkpoint_capture_record_sequence": 2,
                "external_root": False,
            },
        },
    )
    record(7, "state", 4, 6, {"phase": "successful-place"})
    record(8, "state", 5, 7, {"phase": "done"})
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=8)

    reader = FSRReader(port)
    branch = resolve_terminal_branch(reader)

    assert [(item.first_record_sequence, item.last_record_sequence) for item in branch.segments] == [
        (1, 2),
        (7, 8),
    ]
    assert branch.restore_count == 2
    assert [item.record_sequence for item in reader.records() if branch.contains(item.record_sequence)] == [1, 2, 7, 8]
    projected = branch.project(reader.records("state")[-2], source_sequence=2)
    assert projected.tick == 2
    assert projected.sim_time_s == pytest.approx(0.2)
    assert projected.source_sequence == 2


def test_startup_external_checkpoint_keeps_the_restored_initial_commit() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "target", "schema": "test"})
    writer.define_schema("lifecycle", {"schema": "lifecycle"})
    writer.define_schema("state", {"schema": "state"})
    writer.define_stream(
        "run.lifecycle",
        "lifecycle",
        required=True,
        media_type="application/json",
        payload_codec="fastsim-portable-json-v1",
        attributes={"kind": "run.lifecycle"},
    )
    writer.define_stream(
        "state",
        "state",
        required=True,
        media_type="application/json",
        payload_codec="fastsim-portable-json-v1",
    )
    writer.write_record(
        "state",
        record_sequence=1,
        source_sequence=1,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        payload=_json({"phase": "restored-tick-zero"}),
    )
    writer.write_record(
        "run.lifecycle",
        record_sequence=2,
        source_sequence=1,
        generation=1,
        tick=0,
        sim_time_s=0.0,
        payload=_json(
            {
                "event_kind": "checkpoint_restored",
                "details": {
                    "checkpoint_id": "external",
                    "checkpoint_capture_record_sequence": None,
                    "external_root": True,
                    "initial_commit": True,
                },
            }
        ),
    )
    writer.write_record(
        "state",
        record_sequence=3,
        source_sequence=2,
        generation=1,
        tick=1,
        sim_time_s=0.1,
        payload=_json({"phase": "next"}),
    )
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=3)

    branch = resolve_terminal_branch(FSRReader(port))

    assert [(segment.first_record_sequence, segment.last_record_sequence) for segment in branch.segments] == [(1, 3)]
    assert branch.external_root_count == 1
