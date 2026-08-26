"""Strict JSON and delta helpers for the public realtime protocol."""

from __future__ import annotations

import json
import math
import time
from collections.abc import Mapping
from typing import Any

REALTIME_SCHEMA = "fastsim-realtime/1"
TICKET_SCHEMA = "fastsim-realtime-ticket/1"
MEDIA_SCHEMA = "fastsim-media-signal/1"
WEBSOCKET_SUBPROTOCOL = "fastsim.realtime.v1"
MAX_INBOUND_BYTES = 256 * 1024
MAX_OUTBOUND_BYTES = 4 * 1024 * 1024
MAX_JSON_DEPTH = 32


class ProtocolError(ValueError):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


def decode_message(value: object) -> dict[str, Any]:
    if type(value) is not str:
        raise ProtocolError("malformed_message", "realtime messages must be JSON text")
    if len(value.encode("utf-8")) > MAX_INBOUND_BYTES:
        raise ProtocolError("request_too_large", "the realtime request exceeds 256 KiB")

    def reject_constant(_: str) -> None:
        raise ValueError("non-finite JSON number")

    def unique_pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result: dict[str, object] = {}
        for key, item in pairs:
            if key in result:
                raise ValueError("duplicate JSON object key")
            result[key] = item
        return result

    try:
        decoded = json.loads(value, object_pairs_hook=unique_pairs, parse_constant=reject_constant)
    except (UnicodeError, ValueError, json.JSONDecodeError) as exc:
        raise ProtocolError("malformed_message", "the realtime request is not strict JSON") from exc
    if type(decoded) is not dict:
        raise ProtocolError("malformed_message", "the realtime request must be a JSON object")
    if _depth(decoded) > MAX_JSON_DEPTH:
        raise ProtocolError("malformed_message", "the realtime request nesting exceeds 32 levels")
    return decoded


def encode_message(value: Mapping[str, object]) -> str:
    try:
        encoded = json.dumps(
            dict(value),
            ensure_ascii=False,
            allow_nan=False,
            separators=(",", ":"),
            sort_keys=True,
        )
    except (TypeError, ValueError) as exc:
        raise ProtocolError("internal_error", "the outbound realtime value is not portable JSON") from exc
    if len(encoded.encode("utf-8")) > MAX_OUTBOUND_BYTES:
        raise ProtocolError("payload_too_large", "the outbound realtime message exceeds 4 MiB")
    return encoded


def request_id(value: Mapping[str, object]) -> str:
    candidate = value.get("request_id")
    if (
        type(candidate) is not str
        or not 1 <= len(candidate) <= 128
        or not all(character.isalnum() or character in "._:-" for character in candidate)
    ):
        raise ProtocolError("malformed_message", "request_id is missing or invalid")
    return candidate


def error_message(request: str | None, code: str, message: str, *, retryable: bool = False) -> dict[str, object]:
    result: dict[str, object] = {
        "schema": REALTIME_SCHEMA,
        "type": "error",
        "error": {"code": code, "message": message, "retryable": retryable},
    }
    if request is not None:
        result["request_id"] = request
    return result


def json_patch(before: object, after: object, *, cpu_budget_s: float = 0.005) -> list[dict[str, object]] | None:
    """Return a bounded RFC 6902 patch, or ``None`` when a snapshot is cheaper."""

    started = time.perf_counter()
    operations: list[dict[str, object]] = []

    def walk(old: object, new: object, path: str) -> None:
        if time.perf_counter() - started > cpu_budget_s:
            raise TimeoutError
        if old == new:
            return
        if type(old) is dict and type(new) is dict:
            old_map = old
            new_map = new
            for key in sorted(old_map.keys() - new_map.keys()):
                operations.append({"op": "remove", "path": f"{path}/{_pointer(key)}"})
            for key in sorted(new_map.keys() - old_map.keys()):
                operations.append({"op": "add", "path": f"{path}/{_pointer(key)}", "value": new_map[key]})
            for key in sorted(old_map.keys() & new_map.keys()):
                walk(old_map[key], new_map[key], f"{path}/{_pointer(key)}")
        else:
            operations.append({"op": "replace", "path": path or "", "value": new})
        if len(operations) > 256:
            raise OverflowError

    try:
        walk(before, after, "")
    except (OverflowError, TimeoutError):
        return None
    if not operations:
        return []
    patch_bytes = len(json.dumps(operations, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode())
    snapshot_bytes = len(json.dumps(after, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode())
    return None if patch_bytes >= snapshot_bytes * 0.8 else operations


def _pointer(value: object) -> str:
    return str(value).replace("~", "~0").replace("/", "~1")


def _depth(value: object) -> int:
    if isinstance(value, dict):
        return 1 + max((_depth(item) for item in value.values()), default=0)
    if isinstance(value, (list, tuple)):
        return 1 + max((_depth(item) for item in value), default=0)
    if type(value) is float and not math.isfinite(value):
        raise ProtocolError("malformed_message", "non-finite JSON numbers are forbidden")
    return 1


__all__ = (
    "MAX_INBOUND_BYTES",
    "MAX_OUTBOUND_BYTES",
    "MEDIA_SCHEMA",
    "ProtocolError",
    "REALTIME_SCHEMA",
    "TICKET_SCHEMA",
    "WEBSOCKET_SUBPROTOCOL",
    "decode_message",
    "encode_message",
    "error_message",
    "json_patch",
    "request_id",
)
