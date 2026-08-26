#!/usr/bin/env python3
"""Fail-closed acceptance gate for explicit DROID position and velocity recording."""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import struct
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import Any, TypedDict

from fastsim_recording_format import FSRReader

_RECORD_COMPONENT = "plugin://fastsim/record"
_NUMERIC_STREAM = "observations.numeric"
_CHANNELS = {
    "robot.joint_position": {"schema": "robot.joint-position@1", "unit": "rad"},
    "robot.joint_velocity": {"schema": "robot.joint-velocity@1", "unit": "rad/s"},
}


class AcceptanceError(RuntimeError):
    """The recording is structurally valid but fails the functional acceptance gate."""


class _ChannelCounters(TypedDict):
    finite_value_count: int
    first_tick: int | None
    last_tick: int | None
    record_count: int


def validate_joint_state_recording(
    *,
    config_path: Path,
    fsr_path: Path,
    expected_entity_id: str = "robots.droid",
    expected_size: int = 13,
    expected_dtype: str = "float64",
) -> dict[str, Any]:
    """Validate explicit selection plus real, finite samples for both joint channels."""

    if expected_size < 1:
        raise ValueError("expected_size must be positive")
    if expected_dtype != "float64":
        raise ValueError("this acceptance profile requires expected_dtype='float64'")
    config_bytes = config_path.read_bytes()
    config = _load_config(config_path, config_bytes)
    selected = _validate_explicit_config(config)

    counters: dict[str, _ChannelCounters] = {
        channel: {
            "finite_value_count": 0,
            "first_tick": None,
            "last_tick": None,
            "record_count": 0,
        }
        for channel in _CHANNELS
    }
    with fsr_path.open("rb") as port:
        reader = FSRReader(port)
        if reader.footer.primary_integrity != "complete":
            raise AcceptanceError("FSR primary_integrity must be complete")
        if reader.gaps():
            raise AcceptanceError("FSR contains committed gaps")
        descriptors = _validate_descriptors(
            reader.manifest,
            expected_entity_id=expected_entity_id,
            expected_size=expected_size,
            expected_dtype=expected_dtype,
        )
        try:
            numeric_stream = reader.streams[_NUMERIC_STREAM]
        except KeyError as error:
            raise AcceptanceError(f"FSR has no {_NUMERIC_STREAM!r} stream") from error
        if not numeric_stream.required:
            raise AcceptanceError(f"FSR stream {_NUMERIC_STREAM!r} must be required")

        for reference in reader.records(_NUMERIC_STREAM):
            payload = _decode_payload(reader.read_payload(reference), reference.record_sequence)
            channel = payload.get("channel")
            nested = _sample_entries(payload, reference.record_sequence)
            targeted = [name for name in _CHANNELS if name in nested]
            if not targeted:
                continue
            if len(targeted) != 1 or channel != targeted[0]:
                raise AcceptanceError(
                    f"record {reference.record_sequence} channel projection disagrees with its sample"
                )
            target = targeted[0]
            sample = nested[target]
            value_count = _validate_sample(
                sample,
                channel=target,
                record_sequence=reference.record_sequence,
                expected_entity_id=expected_entity_id,
                expected_size=expected_size,
                expected_dtype=expected_dtype,
            )
            state = counters[target]
            state["record_count"] += 1
            state["finite_value_count"] += value_count
            if state["first_tick"] is None:
                state["first_tick"] = reference.tick
            state["last_tick"] = reference.tick

        for channel, state in counters.items():
            if state["record_count"] < 1:
                raise AcceptanceError(f"{channel!r} is declared in the manifest but has zero actual samples")

        return {
            "status": "passed",
            "config": {
                "path": str(config_path.resolve()),
                "sha256": hashlib.sha256(config_bytes).hexdigest(),
                "explicit_channels": selected,
            },
            "recording": {
                "path": str(fsr_path.resolve()),
                "file_sha256": reader.file_sha256,
                "binary_version": list(reader.footer.binary_version),
                "integrity_profile": reader.footer.integrity_profile,
                "primary_integrity": reader.footer.primary_integrity,
                "gap_count": reader.footer.gap_count,
            },
            "expectations": {
                "entity_id": expected_entity_id,
                "dtype": expected_dtype,
                "shape": [expected_size],
            },
            "channels": {
                channel: {
                    "descriptor": descriptors[channel],
                    **counters[channel],
                }
                for channel in _CHANNELS
            },
        }


def _load_config(path: Path, data: bytes) -> Mapping[str, Any]:
    try:
        if path.suffix.lower() == ".json":
            value = json.loads(data)
        else:
            import yaml

            value = yaml.safe_load(data)
    except (OSError, UnicodeError, ValueError) as error:
        raise AcceptanceError(f"cannot parse source configuration: {type(error).__name__}") from error
    if not isinstance(value, Mapping):
        raise AcceptanceError("source configuration root must be a mapping")
    return value


def _validate_explicit_config(config: Mapping[str, Any]) -> list[str]:
    plugins = _mapping(config.get("plugins"), "config.plugins")
    matches: list[Mapping[str, Any]] = []
    for value in plugins.values():
        if isinstance(value, Mapping) and value.get("use") == _RECORD_COMPONENT:
            matches.append(value)
    if len(matches) != 1:
        raise AcceptanceError("source config must contain exactly one plugin://fastsim/record instance")
    record_config = _mapping(matches[0].get("config"), "Record config")
    streams = _mapping(record_config.get("streams"), "Record config.streams")
    observations = _mapping(streams.get("observations"), "Record config.streams.observations")
    if observations.get("mode") != "explicit":
        raise AcceptanceError("Record observations.mode must be explicit for this functional gate")
    include = _mapping(observations.get("include"), "Record observations.include")
    selected: list[str] = []
    for channel in _CHANNELS:
        entries = [
            value for value in include.values() if isinstance(value, Mapping) and value.get("channel") == channel
        ]
        if len(entries) != 1:
            raise AcceptanceError(f"Record config must explicitly select {channel!r} exactly once")
        entry = entries[0]
        if entry.get("required") is not True or entry.get("every_n_samples") != 1:
            raise AcceptanceError(f"Record config selection {channel!r} must be required at every sample")
        selected.append(channel)
    return selected


def _validate_descriptors(
    manifest: Mapping[str, Any],
    *,
    expected_entity_id: str,
    expected_size: int,
    expected_dtype: str,
) -> dict[str, dict[str, Any]]:
    raw = manifest.get("observations")
    if not isinstance(raw, list):
        raise AcceptanceError("FSR manifest observations must be an array")
    result: dict[str, dict[str, Any]] = {}
    for channel, contract in _CHANNELS.items():
        matches = [
            value
            for value in raw
            if isinstance(value, Mapping)
            and value.get("key") == channel
            and value.get("entity_id") == expected_entity_id
        ]
        if len(matches) != 1:
            raise AcceptanceError(f"FSR manifest must declare one {expected_entity_id}/{channel} descriptor")
        descriptor = matches[0]
        expected = {
            "dtype": expected_dtype,
            "required": True,
            "schema": contract["schema"],
            "shape": [expected_size],
            "unit": contract["unit"],
        }
        for field, value in expected.items():
            if descriptor.get(field) != value:
                raise AcceptanceError(f"manifest descriptor {channel!r} has incorrect {field}")
        result[channel] = {
            "dtype": expected_dtype,
            "entity_id": expected_entity_id,
            "required": True,
            "schema": contract["schema"],
            "shape": [expected_size],
            "unit": contract["unit"],
        }
    return result


def _decode_payload(payload: bytes, record_sequence: int) -> Mapping[str, Any]:
    try:
        value = json.loads(payload)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise AcceptanceError(f"numeric record {record_sequence} is not portable JSON") from error
    return _mapping(value, f"numeric record {record_sequence}")


def _sample_entries(payload: Mapping[str, Any], record_sequence: int) -> dict[str, Mapping[str, Any]]:
    raw = payload.get("values")
    if not isinstance(raw, list):
        raise AcceptanceError(f"numeric record {record_sequence} values must be an array")
    result: dict[str, Mapping[str, Any]] = {}
    for item in raw:
        if not isinstance(item, list) or len(item) != 2 or not isinstance(item[0], str):
            raise AcceptanceError(f"numeric record {record_sequence} contains an invalid sample entry")
        if item[0] in result:
            raise AcceptanceError(f"numeric record {record_sequence} contains a duplicate sample key")
        result[item[0]] = _mapping(item[1], f"numeric record {record_sequence} sample")
    return result


def _validate_sample(
    sample: Mapping[str, Any],
    *,
    channel: str,
    record_sequence: int,
    expected_entity_id: str,
    expected_size: int,
    expected_dtype: str,
) -> int:
    prefix = f"numeric record {record_sequence} sample {channel!r}"
    contract = _CHANNELS[channel]
    key = _mapping(sample.get("key"), f"{prefix}.key")
    entity = _mapping(sample.get("entity_id"), f"{prefix}.entity_id")
    if key.get("value") != channel or entity.get("value") != expected_entity_id:
        raise AcceptanceError(f"{prefix} key or entity is incorrect")
    expected = {
        "dtype": expected_dtype,
        "error_code": None,
        "freshness": "fresh",
        "schema": contract["schema"],
        "shape": [expected_size],
        "unit": contract["unit"],
    }
    for field, value in expected.items():
        if sample.get(field) != value:
            raise AcceptanceError(f"{prefix} has incorrect {field}")
    encoded = _mapping(sample.get("value"), f"{prefix}.value")
    if (
        encoded.get("encoding") != "base64-c-order"
        or encoded.get("dtype") != expected_dtype
        or encoded.get("shape") != [expected_size]
    ):
        raise AcceptanceError(f"{prefix} encoded value contract is incorrect")
    data = encoded.get("data")
    if not isinstance(data, str):
        raise AcceptanceError(f"{prefix} encoded data must be base64 text")
    try:
        raw = base64.b64decode(data, validate=True)
    except ValueError as error:
        raise AcceptanceError(f"{prefix} encoded data is invalid base64") from error
    if len(raw) != expected_size * 8:
        raise AcceptanceError(f"{prefix} encoded byte length does not match its shape and dtype")
    values = struct.unpack(f"={expected_size}d", raw)
    if not all(math.isfinite(value) for value in values):
        raise AcceptanceError(f"{prefix} contains a non-finite value")
    return len(values)


def _mapping(value: object, field: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise AcceptanceError(f"{field} must be a mapping")
    return value


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path, help="exact source FastSim YAML/JSON configuration")
    parser.add_argument("--fsr", required=True, type=Path, help="committed FSR recording to validate")
    parser.add_argument("--entity-id", default="robots.droid")
    parser.add_argument("--expected-size", default=13, type=int)
    parser.add_argument("--report", type=Path, help="optional JSON report path")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        report = validate_joint_state_recording(
            config_path=args.config,
            fsr_path=args.fsr,
            expected_entity_id=args.entity_id,
            expected_size=args.expected_size,
        )
    except (AcceptanceError, OSError, ValueError) as error:
        print(json.dumps({"status": "failed", "error": str(error)}, sort_keys=True), file=sys.stderr)
        return 1
    rendered = json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
    if args.report is not None:
        args.report.write_text(rendered, encoding="utf-8")
    print(rendered, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
