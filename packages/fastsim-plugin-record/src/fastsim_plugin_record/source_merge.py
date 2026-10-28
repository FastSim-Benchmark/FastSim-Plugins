"""Indexed, payload-preserving composition of retained source cells and replay cameras.

This is part of Record's writer transaction, not a post-upload inspection. Payloads
are copied once, without decoding numeric/control/render/image values.
"""

from __future__ import annotations

from bisect import bisect_right
from collections import Counter
from dataclasses import asdict
import json
import math
from typing import Any, Mapping

from fastsim_recording_format import FSRLimits, FSRReader, FSRWriter

SCHEMA = "fastsim-replay-source-data/1"
PROVENANCE = "replay_source"


def _json(value: object) -> bytes:
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def merge_retained_source(
    source: FSRReader,
    replay: FSRReader,
    output: object,
    *,
    source_sha256: str,
    frames: list[dict[str, Any]],
    integrity: str = "structural",
    compression: str = "auto",
    limits: FSRLimits | None = None,
    timeline: str = "source",
    cancelled=None,
    observation_overrides: tuple[str, ...] = (),
) -> dict[str, Any]:
    """Write one derived FSR; retain all real source records in selected frame cells.

    ``frames`` are authenticated successful apply receipts, not timestamp guesses.
    No camera/state interpolation, action synthesis, or cross-gap held values occurs.
    """

    def check_cancelled():
        if cancelled is not None and cancelled():
            raise RuntimeError("retained source merge cancelled")

    check_cancelled()
    if not frames:
        raise ValueError("retained source merge requires successful applied frame receipts")
    if timeline not in {"source", "compact"}:
        raise ValueError("timeline must be source or compact")
    source_manifest = source.manifest
    target_manifest = replay.manifest
    source_streams = source.streams
    refs = source.records(include_gaps=True)
    render = source.records("render.state")
    by_sequence = {r.record_sequence: i for i, r in enumerate(render)}
    source_cells: dict[tuple[int, int], dict[str, Any]] = {}
    target_map: dict[tuple[int, int], dict[str, Any]] = {}
    cells = []
    for frame in frames:
        sequence = frame["source_record_sequence"]
        if sequence not in by_sequence:
            raise ValueError("apply receipt references a missing source render frame")
        index = by_sequence[sequence]
        ref = render[index]
        if (ref.generation, ref.tick, ref.sim_time_s) != (
            frame["source_generation"],
            frame["source_tick"],
            frame["source_sim_time_s"],
        ):
            raise ValueError("apply receipt differs from source render clock")
        target_key = (frame["target_generation"], frame["target_tick"])
        if target_key in target_map or (ref.generation, ref.tick) in source_cells:
            raise ValueError("duplicate source/target replay frame mapping")
        following = render[index + 1] if index + 1 < len(render) else None
        if following is not None and following.generation == ref.generation:
            end_tick, end_time = following.tick, following.sim_time_s
        else:
            # Last cell ends just after the last recorded source tick. The time
            # end is descriptive; tick membership remains exact and half-open.
            generation_refs = [r for r in refs if r.generation == ref.generation]
            end_tick = max(r.tick for r in generation_refs) + 1
            last_time = max(float(r.sim_time_s or 0.0) for r in generation_refs)
            physics_hz = source_manifest.get("rates", {}).get("physics_hz")
            dt = 1.0 / float(physics_hz) if isinstance(physics_hz, (int, float)) and physics_hz > 0 else 0.0
            end_time = last_time + dt
        cell = {
            "generation": ref.generation,
            "start_tick": ref.tick,
            "end_tick_exclusive": end_tick,
            "start_sim_time_s": ref.sim_time_s,
            "end_sim_time_s_exclusive": end_time,
        }
        cells.append(cell)
        source_cells[(ref.generation, ref.tick)] = frame
        target_map[target_key] = frame
    cells.sort(key=lambda c: (c["generation"], c["start_tick"]))
    segments: list[dict[str, Any]] = []
    for cell in cells:
        if segments and (segments[-1]["generation"], segments[-1]["end_tick_exclusive"]) == (
            cell["generation"],
            cell["start_tick"],
        ):
            segments[-1]["end_tick_exclusive"] = cell["end_tick_exclusive"]
            segments[-1]["end_sim_time_s_exclusive"] = cell["end_sim_time_s_exclusive"]
        else:
            segments.append(dict(cell))
    starts = [(s["generation"], s["start_tick"]) for s in segments]

    def selected(ref: Any) -> bool:
        index = bisect_right(starts, (ref.generation, ref.tick)) - 1
        return (
            index >= 0
            and segments[index]["generation"] == ref.generation
            and ref.tick < segments[index]["end_tick_exclusive"]
        )

    output_segments = [dict(s) for s in segments]
    physics_hz = source_manifest.get("rates", {}).get("physics_hz")
    if timeline == "compact":
        if isinstance(physics_hz, bool) or not isinstance(physics_hz, (int, float)) or not math.isfinite(physics_hz) or physics_hz <= 0:
            raise ValueError("compact timeline requires a finite positive source physics_hz")
        cursor = 0
        output_segments = []
        for segment in segments:
            length = segment["end_tick_exclusive"] - segment["start_tick"]
            if length <= 0:
                raise ValueError("compact timeline requires positive source cell lengths")
            output_segments.append({
                "generation": 1, "start_tick": cursor, "end_tick_exclusive": cursor + length,
                "start_sim_time_s": cursor / physics_hz,
                "end_sim_time_s_exclusive": (cursor + length) / physics_hz,
                "source_generation": segment["generation"],
                "source_start_tick": segment["start_tick"],
                "source_end_tick_exclusive": segment["end_tick_exclusive"],
            })
            cursor += length

    def output_clock(generation, tick, sim_time_s):
        if timeline == "source":
            return generation, tick, sim_time_s
        index = bisect_right(starts, (generation, tick)) - 1
        if index < 0 or segments[index]["generation"] != generation or tick >= segments[index]["end_tick_exclusive"]:
            raise ValueError("record clock is outside retained source segments")
        output_tick = output_segments[index]["start_tick"] + tick - segments[index]["start_tick"]
        return 1, output_tick, output_tick / physics_hz

    output_frames = []
    for frame in frames:
        generation, tick, sim_time = output_clock(frame["source_generation"], frame["source_tick"], frame["source_sim_time_s"])
        output_frames.append({**frame, "output_generation": generation, "output_tick": tick, "output_sim_time_s": sim_time})

    selected_refs = [r for r in refs if selected(r)]
    if any(r.kind == "gap" for r in selected_refs):
        # A gap does not contain individual clocks; slicing one would invent
        # membership. Fail explicitly rather than claim a complete merged stream.
        raise ValueError("retained source cell contains an original gap with no per-item clocks")
    replacement = None
    if observation_overrides:
        from .replay_observations import prepare_overrides
        replacement = prepare_overrides(source, replay, selected_refs, target_map, observation_overrides)
    camera_streams = {
        k: v for k, v in replay.streams.items() if v.attributes.get("camera") is not None or k.startswith("cameras.")
    }
    if not camera_streams:
        raise ValueError("retained source merge requires recorded camera streams")
    collision = source.streams.keys() & camera_streams.keys()
    if collision:
        raise ValueError(f"new camera stream IDs collide with source streams: {sorted(collision)}")
    camera_refs = []
    discarded_camera_records = 0
    for ref in replay.records(include_gaps=True):
        if ref.stream_id not in camera_streams:
            continue
        if ref.stream_id.endswith(".intrinsics"):
            continue
        if (ref.generation, ref.tick) not in target_map:
            discarded_camera_records += 1  # prepare-time image before any source frame
            continue
        if ref.kind == "gap":
            raise ValueError("a selected replay camera frame contains a gap")
        camera_refs.append(ref)
    mapped_targets = {(r.generation, r.tick) for r in camera_refs}
    if set(target_map) - mapped_targets:
        raise ValueError("applied source frame has no recorded camera data")
    for stream_id, stream in camera_streams.items():
        if stream.required and stream_id.endswith(".rgb"):
            present = [(r.generation, r.tick) for r in camera_refs if r.stream_id == stream_id]
            if len(present) != len(set(present)) or set(present) != set(target_map):
                raise ValueError(f"required camera stream {stream_id!r} is not complete for every applied frame")
    # Intrinsics are declarations emitted only when calibration changes. Bind
    # the real declaration to its first selected image, never require one/tick.
    calibrations = {}
    intrinsics = {}
    for stream_id, stream in camera_streams.items():
        if stream_id.endswith(".intrinsics"):
            camera = stream.attributes.get("camera", stream_id.removesuffix(".intrinsics"))
            for ref in replay.records(stream_id):
                attrs = replay.read_metadata(ref)["attributes"]
                intrinsics.setdefault((camera, ref.generation, attrs.get("calibration_digest")), []).append(ref)
    for ref in camera_refs:
        if not ref.stream_id.endswith(".rgb"):
            continue
        camera = camera_streams[ref.stream_id].attributes.get("camera", ref.stream_id.removesuffix(".rgb"))
        if not any(key[0] == camera for key in intrinsics):
            if any(k == ref.stream_id.removesuffix(".rgb") + ".intrinsics" for k in camera_streams):
                raise ValueError(f"camera {camera!r} has no calibration declaration")
            continue
        attrs = replay.read_metadata(ref)["attributes"]
        declarations = intrinsics.get((camera, ref.generation, attrs.get("calibration_digest")), ())
        declaration = next((r for r in reversed(declarations) if r.tick <= ref.tick), None)
        if declaration is None:
            raise ValueError(f"camera {camera!r} has no preceding declaration for its calibration digest")
        frame = target_map[(ref.generation, ref.tick)]
        calibrations.setdefault((declaration.record_sequence, frame["source_generation"]), (declaration, frame))
    retained_camera_ids = {r.record_sequence for r in camera_refs} | {
        r.record_sequence for r, _ in calibrations.values()
    }
    discarded_camera_records = sum(
        1
        for r in replay.records(include_gaps=True)
        if r.stream_id in camera_streams and r.record_sequence not in retained_camera_ids
    )
    manifest = dict(source_manifest)
    for field in ("run_id", "name", "plugins", "components", "package_versions", "plan_digest"):
        if field in target_manifest:
            manifest[field] = target_manifest[field]
    source_observations, target_observations = manifest.get("observations", {}), target_manifest.get("observations", {})
    if isinstance(source_observations, dict) and isinstance(target_observations, dict):
        manifest["observations"] = {**source_observations, **target_observations}
    elif isinstance(source_observations, list) and isinstance(target_observations, list):
        observations = {(d.get("entity_id"), d.get("key")): d for d in source_observations}
        for descriptor in target_observations:
            observations.setdefault((descriptor.get("entity_id"), descriptor.get("key")), descriptor)
        manifest["observations"] = list(observations.values())
    metadata = {
        "schema": SCHEMA,
        "mode": "retained_frames",
        "source_fsr_sha256": source_sha256,
        "source_run_id": source_manifest.get("run_id"),
        "segments": output_segments,
        "source_segments": segments,
        "timeline": timeline,
        "payload_clock": "source",
        "source_manifest_asset": "replay.source_manifest",
        "frame_map_asset": "replay.frame_map",
        "target_footer_asset": "replay.target_footer",
        "source_records_retained": len(selected_refs),
        "source_records_dropped": len(refs) - len(selected_refs),
        "camera_records_retained": len(camera_refs) + len(calibrations),
        "static_calibration_declarations": len(calibrations),
        "camera_records_dropped": discarded_camera_records,
    }
    if replacement is not None:
        metadata["observation_overrides"] = list(observation_overrides)
        metadata["observation_override_policy"] = "fresh_replay_replaces_source"
        metadata["observation_override_frames"] = len(target_map)
        # The target descriptor owns every explicitly replaced observation.
        if isinstance(manifest.get("observations"), list):
            overridden = set(observation_overrides)
            def key(d):
                value = d.get("key", "")
                return value.get("value") if isinstance(value, dict) else value
            manifest["observations"] = [d for d in manifest["observations"] if key(d) not in overridden]
            manifest["observations"].extend(d for d in target_observations if key(d) in overridden)
    manifest["source_data"] = metadata
    from .compression import resolve_compression
    writer = FSRWriter(output, limits=limits, integrity=integrity, compression=resolve_compression(compression, integrity), compression_level=6)
    try:
        writer.write_manifest(manifest)
        schemas = source.schemas
        for stream in camera_streams.values():
            document = replay.schemas[stream.record_schema_id]
            if stream.record_schema_id in schemas and schemas[stream.record_schema_id] != document:
                raise ValueError("source and camera schema documents conflict")
            schemas[stream.record_schema_id] = document
        for name, document in schemas.items():
            writer.define_schema(name, document)
        for stream in [*source.streams.values(), *camera_streams.values()]:
            writer.define_stream(
                stream.stream_id,
                stream.record_schema_id,
                required=stream.required,
                media_type=stream.media_type,
                payload_codec=stream.payload_codec,
                attributes=stream.attributes,
            )
        reserved = {
            "replay.source_manifest",
            "replay.frame_map",
            "replay.source_footer",
            "replay.target_manifest",
            "replay.target_footer",
        }
        if reserved & source.assets.keys():
            raise ValueError("source assets collide with replay provenance asset IDs")
        for name, ref in source.assets.items():
            check_cancelled()
            _, payload = source.read_asset(name)
            writer.write_asset(
                name,
                media_type=ref.media_type,
                payload_codec=ref.payload_codec,
                attributes=ref.attributes,
                payload=payload,
            )
        for name, value in [
            ("replay.source_manifest", source_manifest),
            ("replay.target_manifest", target_manifest),
            ("replay.source_footer", asdict(source.footer)),
            ("replay.target_footer", asdict(replay.footer)),
            ("replay.frame_map", output_frames),
        ]:
            writer.write_asset(name, media_type="application/json", payload_codec="raw", payload=_json(value))
        # All original control payloads are preserved only for chunks referenced
        # by retained control records. Out-of-cell evidence is non-temporal context.
        retained_ids = set()
        control_refs = [r for r in refs if r.stream_id.startswith("control.") and r.kind == "record"]

        def chunk_key(payload: bytes):
            try:
                obj = json.loads(payload)
            except (ValueError, UnicodeDecodeError):
                return None
            if not isinstance(obj, dict):
                return None
            chunk = obj.get("chunk", obj)
            if not isinstance(chunk, dict):
                return None
            key = chunk.get("chunk_id")
            return (chunk.get("session_id", obj.get("session_id")), key) if key is not None else None

        for ref in control_refs:
            if selected(ref):
                key = chunk_key(source.read_payload(ref))
                if key is not None:
                    retained_ids.add((ref.generation, key))
        context_count = 0
        for ref in control_refs:
            if selected(ref):
                continue
            envelope, payload = source.read_record(ref)
            if (ref.generation, chunk_key(payload)) not in retained_ids:
                continue
            name = f"replay.control_context.{ref.record_sequence}"
            if name in source.assets:
                raise ValueError("source asset collides with control context")
            writer.write_asset(
                name,
                media_type=source_streams[ref.stream_id].media_type,
                payload_codec=source_streams[ref.stream_id].payload_codec,
                attributes={"source_envelope": envelope, "source_fsr_sha256": source_sha256, "temporal": False},
                payload=payload,
            )
            context_count += 1
        entries = [(r.generation, r.tick, 0, r.record_sequence, source, r, None) for r in selected_refs]
        for ref in camera_refs:
            frame = target_map[(ref.generation, ref.tick)]
            entries.append(
                (frame["source_generation"], frame["source_tick"], 1, ref.record_sequence, replay, ref, frame)
            )
        for ref, frame in calibrations.values():
            entries.append(
                (frame["source_generation"], frame["source_tick"], 1, ref.record_sequence, replay, ref, frame)
            )
        if replacement is not None:
            for ref, frame in replacement.target_records:
                entries.append((frame["source_generation"], frame["source_tick"], 2, ref.record_sequence, replay, ref, frame))
        entries.sort(key=lambda e: e[:4])
        counts: Counter[str] = Counter()
        payload_bytes = 0
        for generation, tick, _, _, reader, ref, frame in entries:
            check_cancelled()
            envelope, payload = reader.read_record(ref)
            attrs = dict(envelope["attributes"])
            if replacement is not None and ref.stream_id == "observations.numeric":
                changed = replacement.source_payloads if frame is None else replacement.target_payloads
                if ref.record_sequence in changed:
                    payload = changed[ref.record_sequence]
                    if payload is None:
                        continue
                    if frame is not None:
                        for name in ("channel", "channel_sequence", "capture_sequence", "observation_sequence"):
                            attrs.pop(name, None)
                    attrs["replay_observation_override"] = {
                        "policy": "fresh_replay_replaces_source",
                        "role": "preserved_source_channels" if frame is None else "fresh_replay_channels",
                    }
            if PROVENANCE in attrs:
                raise ValueError("original record uses reserved replay_source attribute")
            identity = {
                "record_sequence": ref.record_sequence,
                "source_sequence": ref.source_sequence,
                "generation": ref.generation,
                "tick": ref.tick,
                "sim_time_s": ref.sim_time_s,
                "stream_id": ref.stream_id,
                "run_id": (source_manifest if frame is None else target_manifest).get("run_id"),
            }
            if frame is None:
                identity["source_fsr_sha256"] = source_sha256
            else:
                identity["applied_source_frame"] = frame
                if ref.stream_id.endswith(".intrinsics"):
                    identity["role"] = "static_calibration_declaration"
            attrs[PROVENANCE] = identity
            generation, tick, output_time = output_clock(
                generation, tick, ref.sim_time_s if frame is None else frame["source_sim_time_s"]
            )
            counts[ref.stream_id] += 1
            writer.write_record(
                ref.stream_id,
                record_sequence=writer.next_record_sequence,
                source_sequence=counts[ref.stream_id],
                generation=generation,
                tick=tick,
                sim_time_s=output_time,
                attributes=attrs,
                payload=payload,
            )
            payload_bytes += len(payload)
        completion = dict(replay.footer.completion)
        completion["source_data"] = {**metadata, "control_context_assets": context_count}
        count = writer.next_record_sequence - 1
        writer.finalize(
            completion=completion, last_record_sequence=count, primary_integrity="complete", command_replayable=False
        )
        return {
            "manifest": manifest,
            "completion": completion,
            "last_record_sequence": count,
            "record_count": count,
            "gap_count": 0,
            "payload_bytes": payload_bytes,
            "streams": dict(counts),
        }
    finally:
        writer.close()
