"""Small, explicit codec registry for self-described FSR payloads."""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Mapping
from typing import Any

from fastsim_recording_format import FSRLimitError, StreamDefinition

from .errors import ReplayCodecError
from .model import NumericFrame, RGBFrame, freeze_portable

_JSON_CODECS = frozenset(
    {
        "fastsim-json-v1",
        "utf8-json-v1",
        "fastsim-control-json-v1",
        "fastsim-applied-control-frame-json-v1",
        "fastsim-applied-control-json-v1",
        "fastsim-control-result-json-v1",
        "fastsim-observation-json-v1",
        "fastsim-portable-json-v1",
    }
)
_RGB_CODECS = frozenset({"rgb24-srgb", "raw-rgb24-srgb"})
_CALIBRATION_CODECS = frozenset({"float64-le"})
_MAX_JSON_INTEGER_CHARS = 1024
_MAX_JSON_FLOAT_CHARS = 128


def decode_payload(
    stream: StreamDefinition,
    payload: bytes,
    *,
    max_json_nodes: int = 1_000_000,
    max_json_depth: int = 64,
) -> object:
    """Decode exactly the codec declared by one validated stream definition."""

    codec = stream.payload_codec
    kind = _attribute_text(stream.attributes, "kind")
    if codec in _JSON_CODECS:
        return _decode_json(payload, max_nodes=max_json_nodes, max_depth=max_json_depth)
    if codec in _RGB_CODECS:
        return _decode_rgb(stream, payload)
    if codec in _CALIBRATION_CODECS:
        return _decode_float64(stream, payload)
    if codec == "raw":
        if _is_rgb_or_calibration(kind, stream):
            raise ReplayCodecError("RGB and calibration streams require an explicit supported codec")
        return payload
    raise ReplayCodecError(f"unsupported FSR payload codec: {codec!r}")


def _decode_rgb(stream: StreamDefinition, payload: bytes) -> RGBFrame:
    attributes = stream.attributes
    shape = _shape(attributes)
    if len(shape) != 3 or shape[2] != 3:
        raise ReplayCodecError("RGB stream shape must be [height,width,3]")
    height, width, _ = shape
    if _attribute_text(attributes, "dtype") != "uint8":
        raise ReplayCodecError("RGB stream dtype must be uint8")
    if _attribute_text(attributes, "layout") != "HWC":
        raise ReplayCodecError("RGB stream layout must be HWC")
    if _attribute_text(attributes, "color_space") != "srgb":
        raise ReplayCodecError("RGB stream color_space must be srgb")
    expected = _checked_product(shape)
    if len(payload) != expected:
        raise ReplayCodecError(f"RGB payload has {len(payload)} bytes; expected {expected}")
    return RGBFrame(width=width, height=height, pixels_rgb24=payload)


def _decode_float64(stream: StreamDefinition, payload: bytes) -> NumericFrame:
    shape = _shape(stream.attributes)
    if _attribute_text(stream.attributes, "dtype") != "float64":
        raise ReplayCodecError("float64-le stream dtype must be float64")
    count = _checked_product(shape)
    expected = count * 8
    if len(payload) != expected:
        raise ReplayCodecError(f"float64 payload has {len(payload)} bytes; expected {expected}")
    values = struct.unpack(f"<{count}d", payload)
    if any(not math.isfinite(value) for value in values):
        raise ReplayCodecError("numeric payload contains a non-finite value")
    return NumericFrame(shape=shape, dtype="float64", values=tuple(values))


def _decode_json(payload: bytes, *, max_nodes: int, max_depth: int) -> object:
    if type(max_nodes) is not int or max_nodes < 1 or type(max_depth) is not int or max_depth < 1:
        raise ValueError("JSON limits must be positive exact integers")

    def reject_constant(value: str) -> None:
        raise ReplayCodecError(f"JSON payload contains non-finite number {value!r}")

    def unique_pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result: dict[str, object] = {}
        for key, value in pairs:
            if key in result:
                raise ReplayCodecError(f"JSON payload contains duplicate key {key!r}")
            result[key] = value
        return result

    def parse_integer(token: str) -> int:
        if len(token) > _MAX_JSON_INTEGER_CHARS:
            raise ReplayCodecError("JSON integer token exceeds the hard length limit")
        try:
            return int(token)
        except (ValueError, OverflowError) as error:
            raise ReplayCodecError("JSON integer token is invalid") from error

    def parse_float(token: str) -> float:
        if len(token) > _MAX_JSON_FLOAT_CHARS:
            raise ReplayCodecError("JSON float token exceeds the hard length limit")
        try:
            value = float(token)
        except (ValueError, OverflowError) as error:
            raise ReplayCodecError("JSON float token is invalid") from error
        if not math.isfinite(value):
            raise ReplayCodecError("JSON float token is not finite")
        return value

    try:
        _validate_json_nesting(payload, max_depth=max_depth)
        value = json.loads(
            payload,
            parse_constant=reject_constant,
            parse_float=parse_float,
            parse_int=parse_integer,
            object_pairs_hook=unique_pairs,
        )
    except (ReplayCodecError, FSRLimitError):
        raise
    except UnicodeDecodeError as error:
        raise ReplayCodecError("JSON payload is not valid UTF-8") from error
    except json.JSONDecodeError as error:
        raise ReplayCodecError(f"JSON payload is invalid: {error.msg}") from error
    except (OverflowError, RecursionError, ValueError) as error:
        raise ReplayCodecError(f"JSON payload cannot be decoded safely: {type(error).__name__}") from error
    _validate_json_tree(value, max_nodes=max_nodes, max_depth=max_depth)
    return freeze_portable(value)


def _validate_json_nesting(payload: bytes, *, max_depth: int) -> None:
    """Bound container nesting before the recursive stdlib decoder sees input."""

    depth = 0
    in_string = False
    escaped = False
    for byte in payload:
        if in_string:
            if escaped:
                escaped = False
            elif byte == 0x5C:  # backslash
                escaped = True
            elif byte == 0x22:  # quote
                in_string = False
            continue
        if byte == 0x22:
            in_string = True
        elif byte in {0x5B, 0x7B}:  # [ or {
            depth += 1
            if depth > max_depth:
                raise FSRLimitError(f"decoded JSON exceeds depth {max_depth}")
        elif byte in {0x5D, 0x7D}:  # ] or }
            depth -= 1
            if depth < 0:
                return  # stdlib decoder reports the exact syntax failure


def _validate_json_tree(value: object, *, max_nodes: int, max_depth: int) -> None:
    stack: list[tuple[object, int]] = [(value, 0)]
    count = 0
    while stack:
        item, depth = stack.pop()
        count += 1
        if count > max_nodes:
            raise FSRLimitError(f"decoded JSON exceeds {max_nodes} nodes")
        if depth > max_depth:
            raise FSRLimitError(f"decoded JSON exceeds depth {max_depth}")
        if item is None or type(item) in {bool, int, str}:
            continue
        if type(item) is float:
            if not math.isfinite(item):
                raise ReplayCodecError("JSON payload contains a non-finite value")
            continue
        if isinstance(item, dict):
            stack.extend((nested, depth + 1) for nested in item.values())
            continue
        if isinstance(item, list):
            stack.extend((nested, depth + 1) for nested in item)
            continue
        raise ReplayCodecError("JSON payload contains an unsupported value")


def _shape(attributes: Mapping[str, Any]) -> tuple[int, ...]:
    raw = attributes.get("shape")
    if not isinstance(raw, (tuple, list)) or not raw:
        raise ReplayCodecError("self-described numeric/media stream requires a non-empty shape")
    result: list[int] = []
    for value in raw:
        if type(value) is not int or value < 1:
            raise ReplayCodecError("stream shape dimensions must be positive exact integers")
        result.append(value)
    return tuple(result)


def _checked_product(values: tuple[int, ...]) -> int:
    result = 1
    for value in values:
        if result > (1 << 63) // value:
            raise ReplayCodecError("stream shape product overflows the supported bound")
        result *= value
    return result


def _attribute_text(attributes: Mapping[str, Any], key: str) -> str | None:
    value = attributes.get(key)
    return value if type(value) is str else None


def _is_rgb_or_calibration(kind: str | None, stream: StreamDefinition) -> bool:
    if kind in {"media", "camera.rgb", "calibration"}:
        return True
    schema = stream.record_schema_id
    return "camera.rgb" in schema or "intrinsics" in schema or "extrinsics" in schema


__all__ = ("decode_payload",)
