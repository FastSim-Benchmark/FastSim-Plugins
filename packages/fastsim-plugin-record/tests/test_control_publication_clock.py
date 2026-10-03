import json
from dataclasses import dataclass
from io import BytesIO
from types import SimpleNamespace

import pytest
from fastsim_recording_format import FSRIntegrityError, FSRReader, FSRWriter

from fastsim_plugin_record.pumps import ControlTranslator


@dataclass(frozen=True)
class Result:
    final_observation: object = None
    value: float = 0.12345678901234567


def envelope(seq, *, source=(1, 10, 0.37), publication=(1, 10, 0.37), kind="chunk_result"):
    fields = dict(
        kind=kind,
        sequence=seq,
        record_sequence=seq,
        generation=source[0],
        sim_tick=source[1],
        sim_time_s=source[2],
        estimated_size_bytes=1024,
        payload=Result(),
    )
    if publication is not None:
        fields.update(
            zip(("publication_generation", "publication_sim_tick", "publication_sim_time_s"), publication, strict=True)
        )
    return SimpleNamespace(**fields)


@pytest.mark.parametrize("kind", ["submission_rejected", "chunk_result"])
def test_publication_clock_preserves_missing_source_and_payload(kind):
    e = envelope(1, source=(1, None, None), publication=(2, 0, 0.0), kind=kind)
    item = ControlTranslator()(e).capture
    assert (item.generation, item.tick, item.sim_time_s) == (2, 0, 0.0)
    assert item.payload.value is e.payload
    assert item.payload.value.final_observation is None
    assert item.payload.value.value == 0.12345678901234567
    assert item.attributes["audit_source_generation"] == 1
    assert item.attributes["audit_source_sim_tick"] is None
    assert item.attributes["audit_source_sim_time_s"] is None
    assert item.attributes["record_clock_source"] == "publication"


def test_legacy_complete_clock_remains_compatible():
    item = ControlTranslator()(envelope(1, source=(1, 23, 1.021), publication=None)).capture
    assert (item.generation, item.tick, item.sim_time_s) == (1, 23, 1.021)
    assert item.attributes["record_clock_source"] == "legacy_source"


@pytest.mark.parametrize(
    "source,pub",
    [
        ((1, 10, None), None),
        ((1, None, 0.1), None),
        ((1, 10, 0.1), (1, None, 0.2)),
        ((1, 10, 0.1), (1, 12, float("nan"))),
    ],
)
def test_missing_or_partial_clock_fails_explicitly(source, pub):
    with pytest.raises(RuntimeError):
        ControlTranslator()(envelope(1, source=source, publication=pub))


def test_results_cancelled_delayed_same_tick_and_generation_finalize():
    translator = ControlTranslator()
    port = BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "publication-clock"})
    writer.define_schema("result/1", {"type": "object"})
    writer.define_stream("control.results", "result/1", required=True)
    cases = [
        ((1, 100, 1.37), (1, 100, 1.37)),
        ((1, 101, None), (1, 101, 1.391)),
        ((1, 90, 1.2), (1, 101, 1.391)),
        ((1, None, None), (2, 0, 0.0)),
    ]
    expected = []
    for seq, (source, publication) in enumerate(cases, 1):
        e = envelope(seq, source=source, publication=publication)
        c = translator(e).capture
        payload = json.dumps({"final_observation": None, "value": e.payload.value}).encode()
        expected.append(payload)
        writer.write_record(
            c.stream_id,
            record_sequence=c.record_sequence,
            source_sequence=c.source_sequence,
            generation=c.generation,
            tick=c.tick,
            sim_time_s=c.sim_time_s,
            payload=payload,
            attributes=dict(c.attributes),
        )
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=4)
    port.seek(0)
    reader = FSRReader(port, validation="finalized")
    refs = reader.records("control.results")
    assert [(r.generation, r.tick, r.sim_time_s) for r in refs] == [x[1] for x in cases]
    assert [reader.read_record(r)[1] for r in refs] == expected
    assert [
        (attrs["audit_source_generation"], attrs["audit_source_sim_tick"], attrs["audit_source_sim_time_s"])
        for attrs in [reader.read_record(r)[0]["attributes"] for r in refs]
    ] == [x[0] for x in cases]


def test_publication_regression_is_not_clamped_or_sorted():
    tr = ControlTranslator()
    a = tr(envelope(1, publication=(1, 20, 0.8))).capture
    b = tr(envelope(2, publication=(1, 21, 0.7))).capture
    assert b.sim_time_s == 0.7
    p = BytesIO()
    w = FSRWriter(p)
    w.write_manifest({"run_id": "bad-clock"})
    w.define_schema("result/1", {})
    w.define_stream("control.results", "result/1", required=True)
    for c in [a]:
        w.write_record(
            c.stream_id,
            record_sequence=c.record_sequence,
            source_sequence=c.source_sequence,
            generation=c.generation,
            tick=c.tick,
            sim_time_s=c.sim_time_s,
            payload=b"{}",
        )
    with pytest.raises(FSRIntegrityError, match="simulation time moves backwards"):
        w.write_record(
            b.stream_id,
            record_sequence=b.record_sequence,
            source_sequence=b.source_sequence,
            generation=b.generation,
            tick=b.tick,
            sim_time_s=b.sim_time_s,
            payload=b"{}",
        )


def test_concurrent_core_publication_and_record_translation_preserve_queue_order():
    from concurrent.futures import ThreadPoolExecutor

    from fastsim.control.audit import ControlAuditHub, ControlAuditOverloadPolicy
    from fastsim.control.contracts import ControlEvent, ControlEventKind
    from fastsim.runtime import RuntimePublicationClock

    # Every publication samples the same real test-runtime instant. The source
    # event clocks differ and may arrive out of order; they remain payload data.
    clock = RuntimePublicationClock(1, 500, 17.125)
    hub = ControlAuditHub(
        record_sequence_allocator=iter(range(1, 33)).__next__,
        publication_clock_provider=lambda: clock,
    )
    subscription = hub.subscribe(32, 1024 * 1024, ControlAuditOverloadPolicy.FAIL_RUN)

    def publish(i):
        return hub.publish_event(
            ControlEvent(
                sequence=i,
                kind=ControlEventKind.SESSION_HEARTBEAT,
                generation=1,
                sim_tick=i,
                sim_time_s=i * 0.071,
                received_monotonic_ns=1000 + i,
                session_id="clock-test",
            )
        )

    try:
        with ThreadPoolExecutor(max_workers=8) as pool:
            published = list(pool.map(publish, range(1, 33)))
        queued = [subscription.get(0) for _ in range(32)]
        assert [e.sequence for e in queued] == list(range(1, 33))
        assert {id(e) for e in queued} == {id(e) for e in published}
        translator = ControlTranslator()
        captures = [translator(e).capture for e in queued]
        assert [c.record_sequence for c in captures] == list(range(1, 33))
        assert [c.source_sequence for c in captures] == list(range(1, 33))
        assert [(c.generation, c.tick, c.sim_time_s) for c in captures] == [
            (e.generation, e.sim_tick, e.sim_time_s) for e in queued
        ]
        assert all(c.payload.value is e.payload for c, e in zip(captures, queued, strict=True))
    finally:
        subscription.close()
        hub.close()


@pytest.mark.parametrize("kind", ["submitted", "chunk_accepted", "control_event", "applied_frame"])
def test_complete_nonresult_source_clock_is_not_retimed(kind):
    c = ControlTranslator()(envelope(1, source=(1, 11, 0.725), publication=(2, 99, 5.125), kind=kind)).capture
    assert (c.generation, c.tick, c.sim_time_s) == (1, 11, 0.725)
    assert c.attributes["record_clock_source"] == "legacy_source"


def test_preprepare_publication_generation_zero_is_not_guessed():
    with pytest.raises(RuntimeError, match="publication generation"):
        ControlTranslator()(envelope(1, source=(1, None, None), publication=(0, 0, 0.0)))


@pytest.mark.parametrize("kind", ["submitted", "chunk_accepted", "control_event", "applied_frame"])
def test_source_clock_stream_does_not_mix_clock_domains(kind):
    with pytest.raises(RuntimeError):
        ControlTranslator()(envelope(1, source=(1, None, None), publication=(1, 20, 0.8), kind=kind))
