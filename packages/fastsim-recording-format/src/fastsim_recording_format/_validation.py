"""Small strict value validators shared by reader and writer."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from typing import Any

from .errors import FSRFormatError

_IDENTIFIER = re.compile(r"[A-Za-z0-9][A-Za-z0-9._:/-]{0,255}\Z")


def require_identifier(value: object, *, field: str) -> str:
    if not isinstance(value, str) or _IDENTIFIER.fullmatch(value) is None:
        raise FSRFormatError(f"{field} must be a 1..256 character portable identifier")
    return value


def require_string(value: object, *, field: str, max_length: int = 1024, allow_empty: bool = False) -> str:
    if not isinstance(value, str):
        raise FSRFormatError(f"{field} must be a string")
    if (not allow_empty and not value) or len(value) > max_length:
        minimum = 0 if allow_empty else 1
        raise FSRFormatError(f"{field} length must be {minimum}..{max_length}")
    return value


def require_int(value: object, *, field: str, minimum: int = 0, maximum: int = (1 << 64) - 1) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < minimum or value > maximum:
        raise FSRFormatError(f"{field} must be an integer in [{minimum}, {maximum}]")
    return value


def require_float(value: object, *, field: str, minimum: float = 0.0) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise FSRFormatError(f"{field} must be a finite number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise FSRFormatError(f"{field} must be a finite number") from exc
    if not math.isfinite(result) or result < minimum:
        raise FSRFormatError(f"{field} must be finite and >= {minimum}")
    return result


def require_bool(value: object, *, field: str) -> bool:
    if not isinstance(value, bool):
        raise FSRFormatError(f"{field} must be a boolean")
    return value


def require_mapping(value: object, *, field: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise FSRFormatError(f"{field} must be an object")
    return value


def require_exact_keys(value: Mapping[str, Any], keys: set[str], *, field: str) -> None:
    actual = set(value)
    if actual != keys:
        missing = sorted(keys - actual)
        extra = sorted(actual - keys)
        raise FSRFormatError(f"{field} has invalid keys; missing={missing}, extra={extra}")
