"""Invalid portable lifecycle numbers must stay inside the public FSR boundary."""

import json
from io import BytesIO

import pytest

from fastsim_recording_format import FSRError, FSRReader, FSRWriter, resolve_terminal_branch


def capture_reader(source_time):
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "checkpoint-number"})
    writer.define_schema("lifecycle", {"schema": "lifecycle"})
    writer.define_stream("run.lifecycle", "lifecycle", required=True,
                         media_type="application/json", payload_codec="fastsim-portable-json-v1")
    payload = {"event_kind": "checkpoint_created", "details": {
        "checkpoint_id": "a", "source_tick": 0, "source_sim_time_s": source_time,
    }}
    writer.write_record("run.lifecycle", record_sequence=1, source_sequence=1,
                        generation=1, tick=0, sim_time_s=0.0, payload=json.dumps(payload).encode())
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=1)
    return FSRReader(port)


@pytest.mark.parametrize("source_time", [10**400, -(10**400), -1., True, False, float("nan"),
                                        float("inf"), -float("inf")])
def test_checkpoint_invalid_time_raises_public_fsr_error(source_time) -> None:
    with pytest.raises(FSRError):
        resolve_terminal_branch(capture_reader(source_time))


@pytest.mark.parametrize("source_time", [0, 0.0, 5e-324, 1e200, 1.7976931348623157e308])
def test_checkpoint_finite_time_remains_accepted(source_time) -> None:
    branch = resolve_terminal_branch(capture_reader(source_time))
    assert branch.contains(1)


@pytest.mark.parametrize("operation", ["write", "seek"])
@pytest.mark.parametrize("sim_time", [10**400, -(10**400), None, True, False, -1., float("nan"),
                                     float("inf"), -float("inf")])
def test_record_and_seek_invalid_clock_raises_public_fsr_error(operation, sim_time) -> None:
    if operation == "seek":
        if sim_time is None:
            # No clock bound is a supported seek query, not a missing record clock.
            assert capture_reader(0).seek("run.lifecycle", generation=1, sim_time_s=None) is not None
            return
        with pytest.raises(FSRError):
            capture_reader(0).seek("run.lifecycle", generation=1, sim_time_s=sim_time)
    else:
        writer = FSRWriter(BytesIO())
        writer.write_manifest({"run_id": "invalid-clock"})
        writer.define_schema("state", {"schema": "state"})
        writer.define_stream("state", "state", required=True, media_type="application/octet-stream",
                             payload_codec="opaque")
        with pytest.raises(FSRError):
            writer.write_record("state", record_sequence=1, source_sequence=1,
                                generation=1, tick=0, sim_time_s=sim_time, payload=b"value")
