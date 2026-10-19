"""One evaluation fact stream for live consumers and the unmodified Record plugin."""
from __future__ import annotations

import json
from pathlib import Path

from .artifacts import plain

SCHEMA = "fastsim-evaluation-event/1"
CHUNK_SCHEMA = "fastsim-evaluation-event-chunk/1"


class EvaluationEvents:
    def __init__(self, context, output):
        self.publisher = context.services.require("event.publish")
        self.run_id = context.run_id
        self.instance = context.binding.instance_name if hasattr(context.binding, "instance_name") else "mission_evaluation"
        self.output = Path(output)
        self.sequence = 0

    def publish(self, kind, payload):
        sequence = self.sequence + 1
        value = dict(schema=SCHEMA, run_id=self.run_id, sequence=sequence, kind=kind, payload=plain(payload))
        # Encode and validate before committing either consumer representation.
        encoded = json.dumps(value, ensure_ascii=False, allow_nan=False)
        # Core bounds event trees to 2048 nodes / 64 KiB of text. Chunk the
        # lossless JSON representation so full catalogs and evidence stay inside
        # the existing public event contract without changing Core or Record.
        fragments = [encoded[i:i+12000] for i in range(0, len(encoded), 12000)]
        for part, fragment in enumerate(fragments):
            wire = dict(schema=CHUNK_SCHEMA, run_id=self.run_id, sequence=sequence,
                        part=part, parts=len(fragments), json_fragment=fragment)
            self.publisher.publish("evaluation." + kind, wire)
        with (self.output / "evaluation-events.jsonl").open("a") as stream:
            stream.write(encoded + "\n")
        self.sequence = sequence
        return value


def audit_record(recording, output):
    """Compare each local published fact with its finalized Record event payload."""
    from fastsim_recording_format import FSRReader, FSRTypedReader

    output = Path(output)
    expected = [json.loads(line) for line in (output / "evaluation-events.jsonl").read_text().splitlines()]
    with Path(recording).open("rb") as stream:
        reader = FSRReader(stream, validation="finalized")
        typed = FSRTypedReader.from_validated_reader(reader)
        actual = []
        fragments = []
        identity = None
        for ref in reader.iter_records("plugin.events"):
            decoded = typed.read(ref).decoded
            payload = decoded.get("payload", {})
            if payload.get("schema") != CHUNK_SCHEMA:
                continue
            key = (payload["run_id"], payload["sequence"])
            if payload["part"] == 0:
                if fragments:
                    raise ValueError("Record contains an incomplete evaluation event")
                identity = key
            if identity != key or payload["part"] != len(fragments):
                raise ValueError("Record evaluation event chunks are missing or reordered")
            fragments.append(payload["json_fragment"])
            if len(fragments) == payload["parts"]:
                actual.append(json.loads("".join(fragments)))
                fragments = []
                identity = None
        if fragments:
            raise ValueError("Record ends in an incomplete evaluation event")
    if actual != expected:
        raise ValueError("Finalized Record evaluation events differ from the published facts")
    return dict(schema="fastsim-evaluation-record-audit/1", status="verified", recording=str(recording),
                run_id=expected[0]["run_id"] if expected else None, event_count=len(actual),
                identical_to_live_facts=True, record_code_modified=False)
