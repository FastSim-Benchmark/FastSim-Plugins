"""Declared render-only visibility requests and verified native receipts."""

import re
from collections.abc import Mapping
from types import MappingProxyType

from .errors import ReplayCompatibilityError

FIELDS = frozenset({"entity_id", "relative_prim_path", "expected_visibility", "visibility"})
RECEIPT_FIELDS = FIELDS | {
    "native_prim_path",
    "before_visibility",
    "before_effective_visibility",
    "effective_visibility",
}


def visibility_requests(value, *, mode, compatibility):
    if not isinstance(value, (tuple, list)) or len(value) > 32:
        raise ValueError("render.visibility_overrides must contain at most 32 requests")
    if value and (mode != "render" or compatibility != "strict"):
        raise ValueError("visibility overrides require strict render mode")
    result, seen = [], set()
    for item in value:
        if not isinstance(item, Mapping) or set(item) != FIELDS or any(type(v) is not str for v in item.values()):
            raise ValueError("visibility override requires four exact string fields")
        path = item["relative_prim_path"]
        if (
            item["entity_id"] != "environment"
            or not path
            or len(path) > 1024
            or any(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", part) is None for part in path.split("/"))
        ):
            raise ValueError("visibility override requires an environment-relative prim path")
        if item["expected_visibility"] != "invisible" or item["visibility"] != "inherited":
            raise ValueError("visibility override only supports invisible to inherited")
        key = (item["entity_id"], path)
        if key in seen:
            raise ValueError("duplicate visibility override")
        seen.add(key)
        result.append(MappingProxyType(dict(item)))
    return tuple(result)


def visibility_receipts(requests, value):
    if not isinstance(value, tuple) or len(value) != len(requests):
        raise ReplayCompatibilityError("render visibility receipt count differs from request")
    result = []
    for request, receipt in zip(requests, value, strict=True):
        if (
            not isinstance(receipt, Mapping)
            or set(receipt) != RECEIPT_FIELDS
            or any(type(v) is not str for v in receipt.values())
        ):
            raise ReplayCompatibilityError("render visibility receipt has invalid fields")
        if any(receipt[k] != request[k] for k in FIELDS):
            raise ReplayCompatibilityError("render visibility receipt differs from request")
        if (
            receipt["before_visibility"] != "invisible"
            or receipt["before_effective_visibility"] != "invisible"
            or receipt["effective_visibility"] != "inherited"
            or not receipt["native_prim_path"].startswith("/")
        ):
            raise ReplayCompatibilityError("render visibility receipt does not confirm native visibility")
        result.append(dict(receipt))
    return result
