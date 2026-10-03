"""Explicit fresh replay observation replacement, with exact apply-receipt clocks."""

import copy
import json
from dataclasses import dataclass

NUMERIC = "observations.numeric"


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


@dataclass
class ObservationReplacement:
    source_payloads: dict
    target_payloads: dict
    target_records: list


def prepare_overrides(source, replay, source_refs, target_map, channels):
    wanted = set(channels)
    if len(wanted) != len(channels) or not wanted or any(type(k) is not str or not k for k in wanted):
        raise ValueError("observation override channels must be nonempty and unique")
    if NUMERIC not in source.streams or NUMERIC not in replay.streams:
        raise ValueError("observation overrides require source and replay numeric streams")
    src_stream, dst_stream = source.streams[NUMERIC], replay.streams[NUMERIC]
    if (
        src_stream.record_schema_id != dst_stream.record_schema_id
        or source.schemas[src_stream.record_schema_id] != replay.schemas[dst_stream.record_schema_id]
    ):
        raise ValueError("source and replay numeric schemas conflict")
    gathered = {key: {} for key in target_map}
    first = {}
    for ref in replay.records(NUMERIC, include_gaps=True):
        clock = (ref.generation, ref.tick)
        if clock not in target_map:
            continue
        if ref.kind == "gap":
            raise ValueError("replay numeric gap at a retained frame")
        obj = json.loads(replay.read_payload(ref))
        for key, sample in obj.get("values", ()):
            if key not in wanted:
                continue
            if (
                sample.get("freshness") != "fresh"
                or sample.get("age_ticks") != 0
                or sample.get("value") is None
                or sample.get("error_code")
                or (sample.get("generation"), sample.get("sim_tick")) != clock
            ):
                raise ValueError(f"replay override {key} is not fresh at {clock}")
            if key in gathered[clock]:
                raise ValueError(f"duplicate replay override {key} at {clock}")
            gathered[clock][key] = sample
            first.setdefault(clock, ref)
    for clock, values in gathered.items():
        if values.keys() != wanted:
            missing = sorted(wanted - values.keys())
            raise ValueError(f"replay overrides missing at {clock}: {missing[:8]} ({len(missing)} total)")
    source_payloads = {}
    for ref in source_refs:
        if ref.stream_id != NUMERIC:
            continue
        obj = json.loads(source.read_payload(ref))
        original = obj.get("values", ())
        kept = [entry for entry in original if entry[0] not in wanted]
        if len(kept) != len(original):
            obj["values"] = kept
            source_payloads[ref.record_sequence] = _json(obj) if kept else None
    target_payloads, target_records = {}, []
    for clock, samples in gathered.items():
        frame = target_map[clock]
        ref = first[clock]
        values = []
        for key in sorted(wanted):
            sample = copy.deepcopy(samples[key])
            original_clock = {k: sample.get(k) for k in ("run_id", "generation", "sim_tick", "sim_time_s", "sequence")}
            provenance = dict(sample.get("provenance", {}))
            provenance["replay_observation"] = {
                "policy": "fresh_replay_replaces_source",
                "captured": original_clock,
                "applied_source_frame": frame,
            }
            sample.update(
                generation=frame["source_generation"],
                sim_tick=frame["source_tick"],
                sim_time_s=frame["source_sim_time_s"],
                provenance=provenance,
            )
            values.append([key, sample])
        obj = {
            "run_id": replay.manifest.get("run_id"),
            "generation": frame["source_generation"],
            "sim_tick": frame["source_tick"],
            "sim_time_s": frame["source_sim_time_s"],
            "source_sequence": ref.source_sequence,
            "schema_version": "fastsim.observation/1",
            "values": values,
            "barrier": False,
        }
        target_payloads[ref.record_sequence] = _json(obj)
        target_records.append((ref, frame))
    return ObservationReplacement(source_payloads, target_payloads, target_records)
