from __future__ import annotations

import json
from pathlib import Path

import pytest
from fastsim_recording_format import FSRWriter

from fastsim_plugin_replay.offline import ReplayReader


def _json(value: object) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def test_replay_defaults_to_continuous_terminal_checkpoint_branch(tmp_path: Path) -> None:
    path = tmp_path / "retry.fsr"
    with path.open("w+b") as port:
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

    with ReplayReader.open(path) as replay:
        states = tuple(replay.iter_records("state"))
        assert [item.decoded["phase"] for item in states] == ["pick", "successful-place", "done"]
        assert [item.ref.record_sequence for item in states] == [1, 7, 8]
        assert [item.ref.source_sequence for item in states] == [1, 2, 3]
        assert [item.ref.tick for item in states] == [1, 2, 3]
        assert [item.ref.sim_time_s for item in states] == pytest.approx([0.1, 0.2, 0.3])
        assert replay.terminal_branch.restore_count == 2
