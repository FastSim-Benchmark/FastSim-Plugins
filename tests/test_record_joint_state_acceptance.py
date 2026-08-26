from __future__ import annotations

import base64
import importlib.util
import json
import struct
from pathlib import Path
from types import ModuleType

import pytest
from fastsim_recording_format import FSRWriter

_ROOT = Path(__file__).parents[1]
_SCRIPT = _ROOT / "acceptance" / "scripts" / "validate_record_joint_state.py"
_CONFIG = _ROOT / "acceptance" / "configs" / "record-droid-joint-state-explicit.yaml"
_CHANNELS = {
    "robot.joint_position": ("robot.joint-position@1", "rad"),
    "robot.joint_velocity": ("robot.joint-velocity@1", "rad/s"),
}


def _gate() -> ModuleType:
    spec = importlib.util.spec_from_file_location("validate_record_joint_state", _SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _write_recording(path: Path, *, include_velocity_sample: bool = True) -> Path:
    descriptors = [
        {
            "dtype": "float64",
            "entity_id": "robots.droid",
            "key": channel,
            "required": True,
            "schema": schema,
            "shape": [13],
            "unit": unit,
        }
        for channel, (schema, unit) in _CHANNELS.items()
    ]
    with path.open("w+b") as port:
        writer = FSRWriter(port)
        writer.write_manifest({"observations": descriptors, "run_id": "joint-state-gate"})
        writer.define_schema("fastsim-observation-selection/1", {"type": "object"})
        writer.define_stream(
            "observations.numeric",
            "fastsim-observation-selection/1",
            required=True,
            media_type="application/vnd.fastsim.observation+json",
            payload_codec="fastsim-observation-json-v1",
            attributes={"kind": "observation"},
        )
        selected = tuple(_CHANNELS) if include_velocity_sample else ("robot.joint_position",)
        for sequence, channel in enumerate(selected, start=1):
            schema, unit = _CHANNELS[channel]
            values = tuple(float(sequence + index) / 10.0 for index in range(13))
            encoded = base64.b64encode(struct.pack("=13d", *values)).decode("ascii")
            payload = {
                "channel": channel,
                "values": [
                    [
                        channel,
                        {
                            "dtype": "float64",
                            "entity_id": {"value": "robots.droid"},
                            "error_code": None,
                            "freshness": "fresh",
                            "key": {"value": channel},
                            "schema": schema,
                            "shape": [13],
                            "unit": unit,
                            "value": {
                                "data": encoded,
                                "dtype": "float64",
                                "encoding": "base64-c-order",
                                "shape": [13],
                            },
                        },
                    ]
                ],
            }
            writer.write_record(
                "observations.numeric",
                record_sequence=sequence,
                source_sequence=sequence,
                generation=1,
                tick=sequence - 1,
                sim_time_s=(sequence - 1) / 60.0,
                payload=json.dumps(payload, separators=(",", ":"), sort_keys=True).encode(),
            )
        writer.finalize(
            completion={"status": "complete"},
            last_record_sequence=len(selected),
            primary_integrity="complete",
        )
    return path


def test_joint_state_gate_requires_real_finite_samples_for_both_explicit_channels(tmp_path: Path) -> None:
    gate = _gate()
    recording = _write_recording(tmp_path / "joint-state.fsr")

    report = gate.validate_joint_state_recording(config_path=_CONFIG, fsr_path=recording)

    assert report["status"] == "passed"
    assert report["config"]["explicit_channels"] == list(_CHANNELS)
    for channel in _CHANNELS:
        assert report["channels"][channel]["record_count"] == 1
        assert report["channels"][channel]["finite_value_count"] == 13


def test_joint_state_gate_rejects_descriptor_only_velocity_without_a_sample(tmp_path: Path) -> None:
    gate = _gate()
    recording = _write_recording(tmp_path / "missing-velocity.fsr", include_velocity_sample=False)

    with pytest.raises(gate.AcceptanceError, match=r"velocity.*zero actual samples"):
        gate.validate_joint_state_recording(config_path=_CONFIG, fsr_path=recording)


def test_joint_state_gate_rejects_all_numeric_instead_of_explicit_selection(tmp_path: Path) -> None:
    gate = _gate()
    recording = _write_recording(tmp_path / "joint-state.fsr")
    config = tmp_path / "all-numeric.json"
    config.write_text(
        json.dumps(
            {
                "plugins": {
                    "record": {
                        "use": "plugin://fastsim/record",
                        "config": {"streams": {"observations": {"mode": "all_numeric", "include": {}}}},
                    }
                }
            }
        ),
        encoding="utf-8",
    )

    with pytest.raises(gate.AcceptanceError, match="must be explicit"):
        gate.validate_joint_state_recording(config_path=config, fsr_path=recording)
