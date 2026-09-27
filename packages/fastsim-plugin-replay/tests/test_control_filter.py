from dataclasses import replace
from types import SimpleNamespace

import pytest
from _replay_fixtures import make_chunk, write_recording
from test_render_state import _config, _frame, _limits

from fastsim_plugin_replay.config import ReplayConfig
from fastsim_plugin_replay.control_intervals import contains_tick, load_control_intervals
from fastsim_plugin_replay.errors import ReplayInputError
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_plugin_replay.render_state import load_render_state_schedule


def result(chunk, start, end, applied=1):
    return dict(
        session_id=chunk.session_id,
        chunk_id=chunk.chunk_id,
        started_tick=start,
        finished_tick=end,
        applied_frames=applied,
    )


def test_filter_drops_idle_without_decoding_and_keeps_exact_source_provenance(tmp_path, monkeypatch):
    chunks = (make_chunk(1), make_chunk(2))
    path = write_recording(
        tmp_path / "states.fsr",
        chunks=chunks,
        render_state_frames=tuple(_frame(i) for i in range(1, 9)),
        control_results=(result(chunks[0], 2, 3), result(chunks[1], 6, 7)),
    )
    summary = {}
    with ReplayReader.open(path) as reader:
        read_ticks = []
        original = reader._projected_record

        def read(ref, sequence):
            if ref.stream_id == "render.state":
                read_ticks.append(ref.tick)
            return original(ref, sequence)

        monkeypatch.setattr(reader, "_projected_record", read)
        frames = load_render_state_schedule(reader, replace(_limits(), control_only=True), selection_summary=summary)
    assert read_ticks == [2, 3, 6, 7]  # No decode/read for idle source payloads.
    assert [f.sim_tick for f in frames] == read_ticks
    assert [f.sequence for f in frames] == [1, 2, 3, 4]
    assert [f.sim_time_s for f in frames] == pytest.approx([i / 30 for i in read_ticks])
    assert summary == dict(
        control_only=True,
        source_render_state_frames=8,
        control_filtered_frames=4,
        geometry_only_frames=0,
        kept_render_state_frames=4,
    )


def test_default_keeps_idle_and_opt_in_requires_real_results(tmp_path):
    path = write_recording(tmp_path / "no-results.fsr", render_state_frames=tuple(_frame(i) for i in range(1, 5)))
    with ReplayReader.open(path) as reader:
        assert len(load_render_state_schedule(reader, _limits())) == 4
        with pytest.raises(ReplayInputError, match="control.results"):
            load_render_state_schedule(reader, replace(_limits(), control_only=True))


def test_generation_session_identity_and_overlapping_intervals():
    def rec(generation, payload):
        return SimpleNamespace(ref=SimpleNamespace(generation=generation), decoded=payload)

    a = dict(session_id="a", chunk_id="x")
    b = dict(session_id="b", chunk_id="x")
    records = {
        "control.authored": [rec(1, a), rec(1, b), rec(2, a)],
        "control.results": [
            rec(1, dict(a, started_tick=3, finished_tick=6, applied_frames=2)),
            rec(1, dict(b, started_tick=5, finished_tick=8, applied_frames=2)),
            rec(2, dict(a, started_tick=None, finished_tick=5, applied_frames=0)),
        ],
    }
    reader = SimpleNamespace(
        streams=[SimpleNamespace(stream_id=k) for k in records], iter_records=lambda stream: iter(records[stream])
    )
    spans = load_control_intervals(reader)
    assert spans == {1: ((3, 8),)}
    assert contains_tick(spans, 1, 3) and contains_tick(spans, 1, 8)
    assert not contains_tick(spans, 1, 9)  # Last command holding is idle.
    assert not contains_tick(spans, 2, 4)
    records["control.results"].pop()
    with pytest.raises(ReplayInputError, match="terminal result"):
        load_control_intervals(reader)


def test_config_default_boolean_and_render_only(tmp_path):
    path = write_recording(tmp_path / "config.fsr")
    value = _config(path)
    assert ReplayConfig.from_mapping(value).render.control_only is False
    value["render"]["control_only"] = True
    assert ReplayConfig.from_mapping(value).render.control_only is True
    value["mode"] = "resimulate"
    with pytest.raises(ValueError, match="requires mode render"):
        ReplayConfig.from_mapping(value)
    value["mode"] = "render"
    value["render"]["control_only"] = "true"
    with pytest.raises(ValueError, match="boolean"):
        ReplayConfig.from_mapping(value)
