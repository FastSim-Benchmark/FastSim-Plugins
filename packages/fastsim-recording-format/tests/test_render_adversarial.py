"""Malformed bounded render payloads must fail through the public FSR error boundary."""

import json
import zlib

import pytest

from fastsim_recording_format import FSRError, decode_render_state_payload


def payload(metadata: bytes) -> bytes:
    from fastsim_recording_format.render_state import _HEADER, _MAGIC

    return zlib.compress(_HEADER.pack(_MAGIC, len(metadata)) + metadata)


def metadata() -> dict:
    return {"schema": "fastsim-render-state-frame/1", "articulations": [],
            "particle_fluids": [], "rigids": []}


def test_deep_render_metadata_raises_bounded_fsr_error() -> None:
    raw = b'{"articulations":' + b'[' * 2000 + b'0' + b']' * 2000 + b'}'
    with pytest.raises(FSRError):
        decode_render_state_payload(payload(raw))


@pytest.mark.parametrize("field", ["rigid_position", "geometry_time"])
def test_huge_integer_in_render_float_field_raises_fsr_error(field: str) -> None:
    value = metadata()
    if field == "rigid_position":
        value["rigids"] = [{"entity_id": "objects.box", "position_m": [10 ** 400, 0, 0],
                            "orientation_xyzw": [0, 0, 0, 1], "linear_velocity_m_s": [0, 0, 0],
                            "angular_velocity_rad_s": [0, 0, 0]}]
    else:
        value["geometry_transforms"] = {"generation": 1, "run_id": "run", "sequence": 1,
                                        "sim_tick": 0, "sim_time_s": 10 ** 400, "transform_revision": 1,
                                        "transforms": [], "world_frame_id": "world"}
    with pytest.raises(FSRError):
        decode_render_state_payload(payload(json.dumps(value).encode()))


def test_ordinary_large_finite_numbers_are_preserved() -> None:
    value = metadata()
    value["rigids"] = [{"entity_id": "objects.box", "position_m": [10 ** 200, 0, 0],
                        "orientation_xyzw": [0, 0, 0, 1], "linear_velocity_m_s": [0, 0, 0],
                        "angular_velocity_rad_s": [0, 0, 0]}]
    decoded = decode_render_state_payload(payload(json.dumps(value).encode()))
    assert decoded.rigids[0].position_m[0] == 1e200


@pytest.mark.parametrize("number", [False, True, float("nan"), float("inf"), -float("inf"), -(10 ** 400)])
def test_nonfinite_boolean_and_negative_overflow_positions_fail_closed(number) -> None:
    value = metadata()
    value["rigids"] = [{"entity_id": "objects.box", "position_m": [number, 0, 0],
                        "orientation_xyzw": [0, 0, 0, 1], "linear_velocity_m_s": [0, 0, 0],
                        "angular_velocity_rad_s": [0, 0, 0]}]
    with pytest.raises(FSRError):
        decode_render_state_payload(payload(json.dumps(value).encode()))


@pytest.mark.parametrize("number", [-1.0, -1e200, 0.0, 5e-324, 1.7976931348623157e308])
def test_representable_ieee_positions_remain_accepted(number: float) -> None:
    value = metadata()
    value["rigids"] = [{"entity_id": "objects.box", "position_m": [number, 0, 0],
                        "orientation_xyzw": [0, 0, 0, 1], "linear_velocity_m_s": [0, 0, 0],
                        "angular_velocity_rad_s": [0, 0, 0]}]
    assert decode_render_state_payload(payload(json.dumps(value).encode())).rigids[0].position_m[0] == number
