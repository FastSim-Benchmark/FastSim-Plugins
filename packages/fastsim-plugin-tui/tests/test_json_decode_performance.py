from __future__ import annotations

import json
import math
import statistics
from time import perf_counter_ns
from typing import Any

import pytest

from fastsim_plugin_tui.client import _decode_json_object
from fastsim_plugin_tui.errors import ProtocolFailure


def test_json_decoder_preserves_values_without_a_second_tree_walk() -> None:
    payload = json.dumps(
        {"state": {f"joint_{index}": index / 1000 for index in range(1_000)}},
        separators=(",", ":"),
    ).encode()
    assert _decode_json_object(payload) == json.loads(payload)


@pytest.mark.parametrize("constant", [b"NaN", b"Infinity", b"-Infinity"])
def test_json_decoder_rejects_non_standard_non_finite_constants(constant: bytes) -> None:
    with pytest.raises(ProtocolFailure):
        _decode_json_object(b'{"value":' + constant + b"}")


def test_json_decoder_ab_is_materially_faster_than_the_removed_full_tree_scan() -> None:
    payload = json.dumps(
        {"state": {f"joint_{index}": index / 1000 for index in range(30_000)}},
        separators=(",", ":"),
    ).encode()
    expected = _legacy_decode_and_scan(payload)
    assert _decode_json_object(payload) == expected

    optimized_ms = _median_ms(lambda: _decode_json_object(payload))
    legacy_ms = _median_ms(lambda: _legacy_decode_and_scan(payload))

    # The payload is intentionally large enough that scheduler noise is small.
    # Keep generous headroom while still catching an accidental second O(n) walk.
    assert optimized_ms < legacy_ms * 0.80, (optimized_ms, legacy_ms)


def _median_ms(call: Any, *, rounds: int = 9) -> float:
    call()
    samples: list[float] = []
    for _ in range(rounds):
        started = perf_counter_ns()
        call()
        samples.append((perf_counter_ns() - started) / 1_000_000)
    return statistics.median(samples)


def _legacy_decode_and_scan(payload: bytes) -> dict[str, Any]:
    value = json.loads(payload)
    _legacy_scan(value)
    assert isinstance(value, dict)
    return value


def _legacy_scan(value: object) -> None:
    if value is None or type(value) in {bool, int, str}:
        return
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("non-finite")
        return
    if isinstance(value, list):
        for item in value:
            _legacy_scan(item)
        return
    if isinstance(value, dict):
        for item in value.values():
            _legacy_scan(item)
        return
    raise TypeError(type(value))
