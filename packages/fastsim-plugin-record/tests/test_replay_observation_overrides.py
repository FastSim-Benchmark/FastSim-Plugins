import io
import json

import pytest
from fastsim_recording_format import FSRReader, FSRWriter

from fastsim_plugin_record.source_merge import merge_retained_source

POSE = "robots.g2.frames.left_gripper_center.position"


def sample(value, generation, tick, **kwargs):
    return dict(
        value=value,
        generation=generation,
        sim_tick=tick,
        sim_time_s=tick / 60,
        freshness="fresh",
        age_ticks=0,
        error_code=None,
        provenance={},
        **kwargs,
    )


def fixture(*, missing=False, stale=False, duplicate=False):
    src, dst = io.BytesIO(), io.BytesIO()
    s, d = FSRWriter(src), FSRWriter(dst)
    for w, run in [(s, "source"), (d, "replay")]:
        w.write_manifest({"run_id": run, "rates": {"physics_hz": 60}, "observations": [{"key": POSE, "frame": run}]})
        w.define_schema("numeric", {"schema": "numeric"})
        w.define_stream("observations.numeric", "numeric", required=True)
    s.define_schema("state", {})
    s.define_stream("render.state", "state", required=True)
    d.define_schema("camera", {})
    d.define_stream("cameras.head.rgb", "camera", required=True, attributes={"camera": "head"})
    frames = []
    counts = {}

    def write(w, stream, gen, tick, payload):
        n = w.next_record_sequence
        counts[id(w), stream] = counts.get((id(w), stream), 0) + 1
        w.write_record(
            stream,
            record_sequence=n,
            source_sequence=counts[id(w), stream],
            generation=gen,
            tick=tick,
            sim_time_s=tick / 60,
            payload=payload,
        )
        return n

    for n, tick in enumerate([4, 8]):
        seq = write(s, "render.state", 2, tick, b"state")
        write(
            s,
            "observations.numeric",
            2,
            tick,
            json.dumps({"values": [[POSE, sample([99], 2, tick)], ["joint", sample([17], 2, tick)]]}).encode(),
        )
        target_tick = n + 1
        write(d, "cameras.head.rgb", 7, target_tick, b"jpeg")
        values = [] if missing and n == 1 else [[POSE, sample([n], 7, target_tick)]]
        if stale and n == 1:
            values[0][1]["age_ticks"] = 1
        if duplicate and n == 1:
            values *= 2
        write(d, "observations.numeric", 7, target_tick, json.dumps({"values": values}).encode())
        frames.append(
            dict(
                source_record_sequence=seq,
                source_generation=2,
                source_tick=tick,
                source_sim_time_s=tick / 60,
                target_generation=7,
                target_tick=target_tick,
            )
        )
    for w in [s, d]:
        w.finalize(completion={"status": "complete"}, last_record_sequence=w.next_record_sequence - 1)
    return FSRReader(src), FSRReader(dst), frames


@pytest.mark.parametrize("timeline", ["source", "compact"])
def test_fresh_override_and_original_joint_preservation(timeline):
    source, replay, frames = fixture()
    out = io.BytesIO()
    merge_retained_source(
        source, replay, out, source_sha256="a" * 64, frames=frames, timeline=timeline, observation_overrides=(POSE,)
    )
    merged = FSRReader(out)
    refs = merged.records("observations.numeric")
    payloads = [json.loads(merged.read_payload(r)) for r in refs]
    assert [p["values"][0][0] for p in payloads] == ["joint", POSE, "joint", POSE]
    assert [p["values"][0][1]["value"] for p in payloads] == [[17], [0], [17], [1]]
    assert [r.tick for r in refs] == ([4, 4, 8, 8] if timeline == "source" else [0, 0, 4, 4])
    for p, tick in zip(payloads[1::2], [4, 8], strict=True):
        v = p["values"][0][1]
        assert v["sim_tick"] == tick and v["generation"] == 2
        assert v["provenance"]["replay_observation"]["captured"]["generation"] == 7
    assert merged.manifest["observations"] == [{"key": POSE, "frame": "replay"}]
    assert merged.manifest["source_data"]["observation_override_frames"] == 2


@pytest.mark.parametrize("problem", ["missing", "stale", "duplicate"])
def test_missing_stale_duplicate_fail_closed(problem):
    source, replay, frames = fixture(**{problem: True})
    with pytest.raises(ValueError, match=r"missing|not fresh|duplicate"):
        merge_retained_source(
            source, replay, io.BytesIO(), source_sha256="a" * 64, frames=frames, observation_overrides=(POSE,)
        )


@pytest.mark.parametrize("source_pose_count", [2, 160])
def test_old_and_new_sources_have_identical_246_channel_union(source_pose_count):
    channels = tuple(
        f"robots.g2.frames.link{i // 2}.{'position' if i % 2 == 0 else 'quaternion_xyzw'}" for i in range(160)
    )
    joints = [f"robots.g2.joint.{i}" for i in range(86)]
    source, replay, frames = fixture()

    # Rebuild only numeric payloads, preserving tested frame receipts and camera clocks.
    def rewrite(reader, target):
        port = io.BytesIO()
        w = FSRWriter(port)
        manifest = dict(reader.manifest)
        manifest["observations"] = [
            {"key": k} for k in (channels if target else (*joints, *channels[:source_pose_count]))
        ]
        w.write_manifest(manifest)
        for k, v in reader.schemas.items():
            w.define_schema(k, v)
        for stream in reader.streams.values():
            w.define_stream(stream.stream_id, stream.record_schema_id, required=True, attributes=stream.attributes)
        for r in reader.records():
            _envelope, payload = reader.read_record(r)
            if r.stream_id == "observations.numeric":
                keys = channels if target else (*joints, *channels[:source_pose_count])
                payload = json.dumps({"values": [[key, sample([1], r.generation, r.tick)] for key in keys]}).encode()
            w.write_record(
                r.stream_id,
                record_sequence=r.record_sequence,
                source_sequence=r.source_sequence,
                generation=r.generation,
                tick=r.tick,
                sim_time_s=r.sim_time_s,
                payload=payload,
            )
        w.finalize(completion={"status": "complete"}, last_record_sequence=w.next_record_sequence - 1)
        return FSRReader(port)

    out = io.BytesIO()
    merge_retained_source(
        rewrite(source, False),
        rewrite(replay, True),
        out,
        source_sha256="a" * 64,
        frames=frames,
        observation_overrides=channels,
    )
    merged = FSRReader(out)
    by_tick = {}
    for r in merged.records("observations.numeric"):
        by_tick.setdefault(r.tick, []).extend(k for k, v in json.loads(merged.read_payload(r))["values"])
    assert len(by_tick) == 2
    for keys in by_tick.values():
        assert len(keys) == len(set(keys)) == 246
        assert set(keys) == set(channels) | set(joints)
