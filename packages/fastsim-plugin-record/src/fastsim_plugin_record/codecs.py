"""Worker-only deterministic codecs for portable Core envelopes."""

from __future__ import annotations

import base64
import dataclasses
import json
import math
from collections.abc import Mapping
from enum import Enum
from typing import Any


def encode_portable_json(value: object) -> bytes:
    """Serialize only in the writer worker; never call this from a service pump."""

    return json.dumps(
        _plain(value),
        ensure_ascii=False,
        allow_nan=False,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")


def _plain(value: object) -> Any:
    if value is None or type(value) in {bool, int, str}:
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("portable Record JSON rejects non-finite floats")
        return value
    if isinstance(value, bytes):
        return {"encoding": "base64", "value": base64.b64encode(value).decode("ascii")}
    if isinstance(value, Enum):
        return _plain(value.value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {item.name: _plain(getattr(value, item.name)) for item in dataclasses.fields(value)}
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in sorted(value.items())}
    if isinstance(value, tuple | list):
        return [_plain(item) for item in value]
    if isinstance(value, frozenset | set):
        return sorted((_plain(item) for item in value), key=lambda item: repr(item))
    module = type(value).__module__.split(".", 1)[0]
    if module == "numpy" and hasattr(value, "dtype") and hasattr(value, "shape") and hasattr(value, "tobytes"):
        return {
            "data": base64.b64encode(value.tobytes(order="C")).decode("ascii"),
            "dtype": str(value.dtype),
            "encoding": "base64-c-order",
            "shape": list(value.shape),
        }
    raise TypeError(f"unsupported portable Record value type {type(value).__name__}")


__all__ = ("encode_portable_json",)
