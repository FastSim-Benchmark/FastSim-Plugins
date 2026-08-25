"""Strict canonical JSON support used by every metadata record."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from typing import Any

from .errors import FSRFormatError, FSRLimitError
from .model import FSRLimits


def encode_canonical(value: Mapping[str, Any], *, limits: FSRLimits, limit: int | None = None) -> bytes:
    _validate_json_tree(value, limits=limits)
    try:
        data = json.dumps(
            value,
            ensure_ascii=False,
            allow_nan=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
    except (TypeError, ValueError, UnicodeError) as exc:
        raise FSRFormatError(f"metadata is not canonical JSON: {exc}") from exc
    effective_limit = limits.max_metadata_bytes if limit is None else limit
    if len(data) > effective_limit:
        raise FSRLimitError(f"canonical metadata is {len(data)} bytes; limit is {effective_limit}")
    return data


def decode_canonical_object(data: bytes, *, limits: FSRLimits, limit: int | None = None) -> dict[str, Any]:
    effective_limit = limits.max_metadata_bytes if limit is None else limit
    if len(data) > effective_limit:
        raise FSRLimitError(f"canonical metadata is {len(data)} bytes; limit is {effective_limit}")
    try:
        text = data.decode("utf-8", errors="strict")
        value = json.loads(
            text,
            object_pairs_hook=_reject_duplicate_keys,
            parse_constant=_reject_constant,
            parse_float=_parse_float,
            parse_int=_parse_int,
        )
    except (UnicodeError, ValueError, RecursionError, FSRFormatError, FSRLimitError) as exc:
        if isinstance(exc, (FSRFormatError, FSRLimitError)):
            raise
        if isinstance(exc, RecursionError):
            raise FSRLimitError("JSON metadata nesting exceeds the parser safety limit") from exc
        raise FSRFormatError(f"invalid JSON metadata: {exc}") from exc
    if not isinstance(value, dict):
        raise FSRFormatError("metadata root must be an object")
    _validate_json_tree(value, limits=limits)
    canonical = encode_canonical(value, limits=limits, limit=effective_limit)
    if canonical != data:
        raise FSRFormatError("metadata is valid JSON but is not in canonical byte form")
    return value


def _reject_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise FSRFormatError(f"duplicate JSON key: {key!r}")
        result[key] = value
    return result


def _reject_constant(value: str) -> None:
    raise FSRFormatError(f"non-finite JSON number is forbidden: {value}")


def _parse_int(text: str) -> int:
    digits = text[1:] if text.startswith("-") else text
    if len(digits) > 20:
        raise FSRLimitError("JSON integer token exceeds the supported 64-bit range")
    return int(text)


def _parse_float(text: str) -> float:
    if len(text) > 64:
        raise FSRLimitError("JSON floating-point token exceeds 64 characters")
    value = float(text)
    if not math.isfinite(value):
        raise FSRFormatError("non-finite JSON numbers are forbidden")
    return value


def _validate_json_tree(value: Any, *, limits: FSRLimits) -> None:
    stack: list[tuple[Any, int]] = [(value, 1)]
    nodes = 0
    while stack:
        item, depth = stack.pop()
        nodes += 1
        if nodes > limits.max_json_nodes:
            raise FSRLimitError(f"metadata exceeds {limits.max_json_nodes} JSON nodes")
        if depth > limits.max_json_depth:
            raise FSRLimitError(f"metadata exceeds JSON depth {limits.max_json_depth}")
        if item is None or isinstance(item, (str, bool)):
            continue
        if isinstance(item, int):
            if isinstance(item, bool):
                continue
            if item < -(1 << 63) or item > (1 << 64) - 1:
                raise FSRLimitError("JSON integer is outside the supported 64-bit range")
            continue
        if isinstance(item, float):
            if not math.isfinite(item):
                raise FSRFormatError("non-finite JSON numbers are forbidden")
            continue
        if isinstance(item, Mapping):
            for key, child in item.items():
                if not isinstance(key, str):
                    raise FSRFormatError("JSON object keys must be strings")
                stack.append((child, depth + 1))
            continue
        if isinstance(item, Sequence) and not isinstance(item, (str, bytes, bytearray, memoryview)):
            for child in item:
                stack.append((child, depth + 1))
            continue
        raise FSRFormatError(f"unsupported JSON value type: {type(item).__name__}")
