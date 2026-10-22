import io
import json

import pytest
from fastsim_recording_format import FSRReader, FSRWriter
from fastsim_plugin_record.source_merge import merge_retained_source


def build_source(*, compression=None, payload_padding="", assets=()):
    port = io.BytesIO()
    w = FSRWriter(port, compression=compression)
    w.write_manifest(
        {"run_id": "original", "observations": [{"entity_id": "robot", "key": "joint"}], "rates": {"physics_hz": 60}}
    )
    w.define_schema("opaque", {"meaning": "unchanged"})
    for stream in ["render.state", "observations.numeric", "control.applied", "control.authored", "control.results"]:
        w.define_stream(stream, "opaque", required=True)
    w.write_asset("geometry.1", payload=b"original-asset")
    for name, codec, data in assets:
        w.write_asset(name, payload_codec=codec, payload=data)
    counts = {}
    selected = []
    for tick in range(8):
        streams = ["observations.numeric", "control.applied"]
        if tick % 2 == 0:
            streams.insert(0, "render.state")
        if tick == 0:
            streams.append("control.authored")
        if tick == 7:
            streams.append("control.results")
        for stream in streams:
            counts[stream] = counts.get(stream, 0) + 1
            seq = w.next_record_sequence
            if stream == "render.state" and tick in (0, 4):
                selected.append((seq, tick))
            payload = json.dumps({"tick": tick, "session_id": "s", "chunk_id": "c", "native_field": "keep" + payload_padding}).encode()
            w.write_record(
                stream,
                record_sequence=seq,
                source_sequence=counts[stream],
                generation=2,
                tick=tick,
                sim_time_s=tick / 60,
                attributes={"native_attribute": 17},
                payload=payload,
            )
    w.finalize(completion={"status": "complete"}, last_record_sequence=w.next_record_sequence - 1)
    return FSRReader(port), selected


def build_replay(selected):
    port = io.BytesIO()
    w = FSRWriter(port)
    w.write_manifest({"run_id": "replay", "observations": [{"entity_id": "cam", "key": "rgb"}]})
    w.define_schema("camera", {})
    w.define_stream("cameras.head.rgb", "camera", required=True, attributes={"camera": "head"})
    frames = []
    for i, (seq, tick) in enumerate(selected, 1):
        w.write_record(
            "cameras.head.rgb",
            record_sequence=i,
            source_sequence=i,
            generation=7,
            tick=i,
            sim_time_s=i / 60,
            payload=f"jpeg{i}".encode(),
        )
        frames.append(
            {
                "source_record_sequence": seq,
                "source_generation": 2,
                "source_tick": tick,
                "source_sim_time_s": tick / 60,
                "target_generation": 7,
                "target_tick": i,
            }
        )
    w.finalize(completion={"status": "complete"}, last_record_sequence=len(selected))
    return FSRReader(port), frames


def test_retained_cells_keep_multirate_native_records_and_rebase_camera():
    source, selected = build_source()
    replay, frames = build_replay(selected)
    out = io.BytesIO()
    result = merge_retained_source(source, replay, out, source_sha256="a" * 64, frames=frames)
    merged = FSRReader(out)
    assert [r.tick for r in merged.records("observations.numeric")] == [0, 1, 4, 5]
    assert [r.tick for r in merged.records("control.applied")] == [0, 1, 4, 5]
    assert [(r.generation, r.tick) for r in merged.records("cameras.head.rgb")] == [(2, 0), (2, 4)]
    assert [(s["start_tick"], s["end_tick_exclusive"]) for s in merged.manifest["source_data"]["segments"]] == [
        (0, 2),
        (4, 6),
    ]
    assert merged.manifest["observations"] == [
        {"entity_id": "robot", "key": "joint"},
        {"entity_id": "cam", "key": "rgb"},
    ]
    original = {r.record_sequence: r for r in source.records()}
    for ref in merged.records("observations.numeric"):
        meta, payload = merged.read_record(ref)
        identity = meta["attributes"]["replay_source"]
        assert payload == source.read_payload(original[identity["record_sequence"]])
        assert meta["attributes"]["native_attribute"] == 17
    assert merged.read_asset("geometry.1")[1] == b"original-asset"
    assert json.loads(merged.read_asset("replay.source_manifest")[1])["run_id"] == "original"
    assert not merged.footer.command_replayable
    assert len(merged.records()) == result["record_count"]
    assert list(r.record_sequence for r in merged.records()) == list(range(1, result["record_count"] + 1))
    # Terminal chunk evidence is context, never reinserted as a timed result.
    assert not merged.records("control.results")
    assert any(k.startswith("replay.control_context.") for k in merged.assets)


def test_merge_rejects_misattributed_frame_before_writing():
    source, selected = build_source()
    replay, frames = build_replay(selected)
    frames[0]["source_tick"] = 99
    with pytest.raises(ValueError, match="source render clock"):
        merge_retained_source(source, replay, io.BytesIO(), source_sha256="a" * 64, frames=frames)


def test_merge_rejects_missing_camera_frame():
    source, selected = build_source()
    replay, frames = build_replay(selected)
    frames[0]["target_tick"] = 99
    with pytest.raises(ValueError, match="no recorded camera"):
        merge_retained_source(source, replay, io.BytesIO(), source_sha256="a" * 64, frames=frames)


@pytest.mark.parametrize("frozen_visibility", [False, True])
def test_record_worker_commits_merged_output_through_opaque_lease(tmp_path, frozen_visibility):
    import importlib.util
    from pathlib import Path

    spec = importlib.util.spec_from_file_location("record_worker_fixtures", Path(__file__).with_name("test_worker.py"))
    fixture_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fixture_module)
    FakeWriteLease, FakeReadbackLease = fixture_module.FakeWriteLease, fixture_module.FakeReadbackLease
    from fastsim_plugin_record.worker import RecordWorker
    from fastsim_plugin_record.config import BatchingConfig
    from fastsim_plugin_record.lanes import BoundedLane
    from fastsim_plugin_record.model import StreamSpec, LaneName, OverloadPolicy, CaptureItem

    source, selected = build_source()
    replay, frames = build_replay(selected)
    if frozen_visibility:
        from itertools import count
        from fastsim.application.services import _EventJournal
        from fastsim_plugin_record.pumps import ReplayProvenanceTracker
        tracker = ReplayProvenanceTracker({"plugins": [{"instance": "replay", "identity": "plugin://fastsim/replay"}]})
        journal = _EventJournal(run_id="replay", plan_digest="a" * 64, capacity=16,
                                committed=lambda: None, record_sequence_allocator=count(1).__next__)
        journal.publish(instance="replay", topic="prepared", payload={
            "schema": "fastsim-replay-provenance/1", "mode": "render",
            "source_fsr_sha256": "a" * 64, "source_data": "retained_frames"})
        request = {"entity_id": "environment", "relative_prim_path": "ceilings",
                   "expected_visibility": "invisible", "visibility": "inherited"}
        receipt = {**request, "native_prim_path": "/World/environment/ceilings",
                   "before_visibility": "invisible", "before_effective_visibility": "invisible",
                   "effective_visibility": "inherited"}
        for index, frame in enumerate(frames):
            payload = {**frame, "schema": "fastsim-replay-frame-map/1"}
            if index == 0:
                payload.update(render_visibility_requested=[request], render_visibility_applied=[receipt])
            journal.publish(instance="replay", topic="frame_applied", payload=payload)
        for envelope in journal._capture_history:
            tracker.observe(envelope)
        _, frames = tracker.merge_request()
    path = tmp_path / "source.fsr"
    path.write_bytes(source._port.getvalue())
    stream = StreamSpec(
        stream_id="cameras.head.rgb",
        schema_id="camera",
        lane=LaneName.MEDIA,
        required=True,
        schema_document={},
        media_type="image/jpeg",
        payload_codec="raw",
        attributes={"camera": "head"},
        encoder=lambda x: x,
    )
    lane = BoundedLane(
        LaneName.MEDIA, max_items=10, max_bytes=100000, overload=OverloadPolicy.FAIL_RUN, all_streams_optional=False
    )
    class CountFlushLease(FakeWriteLease):
        flush_count = 0

        def flush(self):
            self.flush_count += 1
            super().flush()

    lease = CountFlushLease()
    worker = RecordWorker(
        lease=lease,
        lanes=[lane],
        streams=[stream],
        manifest={"run_id": "replay"},
        batching=BatchingConfig(10, 100000, 1.0),
        replay_source_data=lambda: ({"source_local_path": str(path), "source_fsr_sha256": "a" * 64}, frames),
    )
    worker.start()
    assert worker.wait_ready(2)
    for i in (1, 2):
        lane.try_publish(
            CaptureItem(
                stream_id="cameras.head.rgb",
                record_sequence=i,
                source_sequence=i,
                generation=7,
                tick=i,
                sim_time_s=i / 60,
                payload=f"jpeg{i}".encode(),
                estimated_size_bytes=100,
                attributes={},
            )
        )
    worker.request_finalize(last_record_sequence=2, completion={"status": "complete"})
    assert worker.wait_written(2)
    assert worker.failure is None, worker.failure
    assert lease.flush_count == 1  # finalized bytes have one durability barrier
    worker.provide_readback(FakeReadbackLease(lease.buffer.getvalue()))
    assert worker.wait_validated(2)
    worker.join(2)
    assert worker.failure is None, worker.failure
    assert worker.validation_receipt is not None
    merged = FSRReader(io.BytesIO(lease.buffer.getvalue()))
    assert len(merged.records("control.applied")) == 4
    assert worker.summary.last_record_sequence == merged.footer.last_record_sequence
    assert not worker.summary.command_replayable
    if frozen_visibility:
        archived = json.loads(merged.read_asset("replay.frame_map")[1])
        assert archived[0]["render_visibility_requested"] == [request]
        assert archived[0]["render_visibility_applied"] == [receipt]
        assert "render_visibility_applied" not in archived[1]


@pytest.mark.parametrize("timeline", ["source", "compact"])
def test_distinct_generations_never_share_cells_or_camera_identity(timeline):
    out = io.BytesIO()
    w = FSRWriter(out)
    w.write_manifest({"run_id": "source", "rates": {"physics_hz": 60}})
    w.define_schema("opaque", {})
    w.define_stream("render.state", "opaque", required=True)
    frames = []
    for generation in (1, 2):
        for tick in (0, 2):
            sequence = w.next_record_sequence
            w.write_record(
                "render.state",
                record_sequence=sequence,
                source_sequence=sequence,
                generation=generation,
                tick=tick,
                sim_time_s=tick / 60,
                payload=b"native",
            )
            if tick == 0:
                frames.append(
                    {
                        "source_record_sequence": sequence,
                        "source_generation": generation,
                        "source_tick": tick,
                        "source_sim_time_s": tick / 60,
                        "target_generation": 7,
                        "target_tick": generation,
                    }
                )
    w.finalize(completion={"status": "complete"}, last_record_sequence=4)
    source = FSRReader(out)
    replay, _ = build_replay([(1, 0), (3, 0)])
    merged_port = io.BytesIO()
    merge_retained_source(source, replay, merged_port, source_sha256="a" * 64, frames=frames, timeline=timeline)
    merged = FSRReader(merged_port)
    assert [(r.generation, r.tick) for r in merged.records("cameras.head.rgb")] == ([(1, 0), (2, 0)] if timeline == "source" else [(1, 0), (1, 2)])
    assert [s["generation"] for s in merged.manifest["source_data"]["segments"]] == ([1, 2] if timeline == "source" else [1, 1])


def test_required_camera_cannot_be_hidden_by_another_camera_record():
    source, selected = build_source()
    replay, frames = build_replay(selected)
    out = io.BytesIO()
    w = FSRWriter(out)
    w.write_manifest({"run_id": "replay"})
    w.define_schema("camera", {})
    for camera in ("head", "wrist"):
        w.define_stream(f"cameras.{camera}.rgb", "camera", required=True, attributes={"camera": camera})
    for i in (1, 2):
        w.write_record(
            "cameras.head.rgb",
            record_sequence=i,
            source_sequence=i,
            generation=7,
            tick=i,
            sim_time_s=i / 60,
            payload=b"jpeg",
        )
    w.finalize(completion={"status": "complete"}, last_record_sequence=2)
    with pytest.raises(ValueError, match="required camera stream"):
        merge_retained_source(source, FSRReader(out), io.BytesIO(), source_sha256="a" * 64, frames=frames)


def test_source_and_camera_name_collision_is_explicit():
    source, selected = build_source()
    _, frames = build_replay(selected)
    out = io.BytesIO()
    w = FSRWriter(out)
    w.write_manifest({"run_id": "replay"})
    w.define_schema("camera", {})
    w.define_stream("observations.numeric", "camera", required=True, attributes={"camera": "head"})
    w.finalize(completion={"status": "complete"}, last_record_sequence=0)
    with pytest.raises(ValueError, match="collide"):
        merge_retained_source(source, FSRReader(out), io.BytesIO(), source_sha256="a" * 64, frames=frames)


@pytest.mark.parametrize("timeline", ["source", "compact"])
def test_static_intrinsics_before_first_frame_are_preserved_by_digest(timeline):
    source, selected = build_source()
    _, frames = build_replay(selected)
    port = io.BytesIO()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "replay"})
    writer.define_schema("camera", {})
    for role in ("rgb", "intrinsics"):
        writer.define_stream(f"cameras.head.{role}", "camera", required=True, attributes={"camera": "head"})
    writer.write_record(
        "cameras.head.intrinsics",
        record_sequence=1,
        source_sequence=1,
        generation=7,
        tick=0,
        sim_time_s=0.0,
        payload=b"original-static-matrix",
        attributes={"calibration_digest": "b" * 64, "calibration_declaration": True},
    )
    for index in (1, 2):
        writer.write_record(
            "cameras.head.rgb",
            record_sequence=index + 1,
            source_sequence=index,
            generation=7,
            tick=index,
            sim_time_s=index / 60,
            payload=b"jpeg",
            attributes={"calibration_digest": "b" * 64},
        )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=3)
    replay = FSRReader(port)
    out = io.BytesIO()
    merge_retained_source(source, replay, out, source_sha256="a" * 64, frames=frames, timeline=timeline)
    merged = FSRReader(out)
    refs = merged.records("cameras.head.intrinsics")
    assert len(refs) == 1
    assert (refs[0].generation, refs[0].tick) == ((2, 0) if timeline == "source" else (1, 0))
    metadata, payload = merged.read_record(refs[0])
    assert payload == b"original-static-matrix"
    assert metadata["attributes"]["replay_source"]["tick"] == 0
    assert metadata["attributes"]["replay_source"]["generation"] == 7
    assert metadata["attributes"]["replay_source"]["role"] == "static_calibration_declaration"
    assert len(merged.records("cameras.head.rgb")) == 2


def test_merge_index_initialization_does_not_read_record_payloads():
    from fastsim_plugin_record.merge_index import MergeIndexReader

    class TrackedPort(io.BytesIO):
        def __init__(self, value):
            super().__init__(value)
            self.ranges = []

        def read(self, size=-1):
            start = self.tell()
            result = super().read(size)
            self.ranges.append((start, self.tell()))
            return result

    source, _ = build_source()
    data = source._port.getvalue()
    port = TrackedPort(data)
    indexed = MergeIndexReader(port)
    for ref in source.records():
        payload_start = ref.offset + ref.size_bytes - ref.payload_length
        assert not any(start < payload_start + ref.payload_length and end > payload_start for start, end in port.ranges)
    assert indexed.manifest == source.manifest
    assert indexed.footer == source.footer
    assert [r.record_sequence for r in indexed.records()] == [r.record_sequence for r in source.records()]
    for ref, original in zip(indexed.records(), source.records(), strict=True):
        assert indexed.read_record(ref) == source.read_record(original)


def test_compact_clock_preserves_multirate_payload_and_adjacent_episode_boundaries():
    source, selected = build_source()
    replay, frames = build_replay(selected)
    out = io.BytesIO()
    merge_retained_source(source, replay, out, source_sha256='a' * 64, frames=frames, timeline='compact')
    merged = FSRReader(out)
    meta = merged.manifest['source_data']
    assert meta['timeline'] == 'compact' and meta['payload_clock'] == 'source'
    assert [(s['start_tick'], s['end_tick_exclusive']) for s in meta['segments']] == [(0, 2), (2, 4)]
    assert [s['source_start_tick'] for s in meta['segments']] == [0, 4]
    assert [(s['start_tick'], s['end_tick_exclusive']) for s in meta['source_segments']] == [(0, 2), (4, 6)]
    refs = merged.records('observations.numeric')
    assert [(r.generation, r.tick, r.sim_time_s) for r in refs] == [(1, t, t / 60) for t in range(4)]
    for ref, original_tick in zip(refs, (0, 1, 4, 5), strict=True):
        envelope, payload = merged.read_record(ref)
        assert json.loads(payload)['tick'] == original_tick
        assert envelope['attributes']['replay_source']['tick'] == original_tick
        assert envelope['attributes']['replay_source']['generation'] == 2
    assert [r.tick for r in merged.records('cameras.head.rgb')] == [0, 2]
    mapping = json.loads(merged.read_asset('replay.frame_map')[1])
    assert [f['output_tick'] for f in mapping] == [0, 2]
    assert [f['source_tick'] for f in mapping] == [0, 4]
    assert meta['segments'][-1]['end_sim_time_s_exclusive'] == 4 / 60


@pytest.mark.parametrize('rate', [None, 0, -1, True, float('inf')])
def test_compact_rejects_invalid_physics_rate_before_writing(rate):
    from types import SimpleNamespace
    source, selected = build_source()
    replay, frames = build_replay(selected)
    class SourceProxy:
        manifest = {**source.manifest, 'rates': {'physics_hz': rate}}
        def __getattr__(self, name):
            return getattr(source, name)
    with pytest.raises(ValueError, match='physics_hz'):
        merge_retained_source(SourceProxy(), replay, io.BytesIO(), source_sha256='a' * 64, frames=frames, timeline='compact')


@pytest.mark.parametrize("source_compression",[None,"zlib"])
@pytest.mark.parametrize("output_compression",["auto","none"])
def test_merge_compressed_source_and_default_final_output(source_compression,output_compression):
    from fastsim_plugin_record.merge_index import MergeIndexReader
    from fastsim_recording_format._binary import FRAME_STRUCT,decode_frame_prefix
    source,selected=build_source(compression=source_compression,payload_padding="repeat"*1000)
    # Exercise the actual indexed merge reader, including compressed selected records.
    source=MergeIndexReader(source._port)
    replay,frames=build_replay(selected)
    out=io.BytesIO()
    merge_retained_source(source,replay,out,source_sha256="a"*64,frames=frames,compression=output_compression)
    merged=FSRReader(out)
    assert merged.footer.binary_version==((1,3) if output_compression=="auto" else (1,2))
    source_refs={r.record_sequence:r for r in source.records()}
    for ref in merged.records("observations.numeric"):
        meta,payload=merged.read_record(ref)
        assert payload==source.read_payload(source_refs[meta["attributes"]["replay_source"]["record_sequence"]])
        header=decode_frame_prefix(out.getvalue()[ref.offset:ref.offset+FRAME_STRUCT.size],allow_compression=True)
        assert header.flags==(1 if output_compression=="auto" else 0)


def test_filtered_merge_preserves_appearance_and_texture_bytes(tmp_path):
    from fastsim_recording_format.appearance import embed_appearance, read_appearance_assets, restore_appearance, APPEARANCE_ASSET_ID, APPEARANCE_CODEC
    image = tmp_path / "source.png"
    image.write_bytes(b"\x89PNG\r\n\x1a\nportable-texture")
    index, textures = embed_appearance({"schema":"unirobosim.appearance/1", "materials":[{"textures":[{"uri":str(image)}]}]})
    source, selected = build_source(assets=[(APPEARANCE_ASSET_ID, APPEARANCE_CODEC, index), *((name, "raw", data) for name, data in textures.items())])
    replay, frames = build_replay(selected)
    out = io.BytesIO()
    merge_retained_source(source, replay, out, source_sha256="a"*64, frames=frames)
    merged = FSRReader(out)
    bundle = read_appearance_assets(merged)
    assert bundle == (index, textures)
    image.unlink()
    restored = restore_appearance(*bundle, tmp_path / "restored")
    from pathlib import Path
    assert Path(restored["materials"][0]["textures"][0]["uri"]).read_bytes() == next(iter(textures.values()))
