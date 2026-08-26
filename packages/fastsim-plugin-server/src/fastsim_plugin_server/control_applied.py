"""Bounded portable projection of FastSim applied-control audit items."""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass

from fastsim.api import ScopedControlAuditSubscription
from fastsim.control import (
    AppliedControlFrame,
    ControlAuditEnvelope,
    ControlAuditGap,
    ControlAuditKind,
    ControlAuditSubscriptionClosedError,
    applied_frame_to_dict,
    encode_applied_frame,
)

CONTROL_APPLIED_BATCH_SCHEMA = "fastsim-control-applied-batch/1"
CONTROL_APPLIED_CAPACITY = 64
CONTROL_APPLIED_MAX_ITEM_BYTES = 1_048_576
CONTROL_APPLIED_MAX_BATCH_BYTES = 1_500_000
CONTROL_APPLIED_MAX_DRAIN_ITEMS = CONTROL_APPLIED_CAPACITY * 2

ControlAppliedItem = ControlAuditEnvelope | ControlAuditGap


@dataclass(frozen=True, slots=True)
class PreparedControlAppliedItem:
    value: dict[str, object]
    serialized_bytes: int


@dataclass(frozen=True, slots=True)
class ControlAppliedDrain:
    batch: dict[str, object] | None
    pending: PreparedControlAppliedItem | None
    closed: bool


def drain_control_applied(subscription: ScopedControlAuditSubscription) -> tuple[ControlAppliedItem, ...]:
    """Drain the bounded item queue and its equally bounded loss ledger."""

    items: list[ControlAppliedItem] = []
    for _index in range(CONTROL_APPLIED_MAX_DRAIN_ITEMS):
        try:
            items.append(subscription.get(0.0))
        except TimeoutError:
            break
    return tuple(items)


def control_applied_batches(items: Sequence[ControlAppliedItem]) -> tuple[dict[str, object], ...]:
    """Serialize ordered envelopes/gaps into bounded realtime batches."""

    batches: list[dict[str, object]] = []
    current: list[dict[str, object]] = []
    current_bytes = 0
    for item in items:
        prepared = _prepare_control_applied_item(item)
        candidate_bytes = current_bytes + prepared.serialized_bytes
        current.append(prepared.value)
        if len(current) > 1 and _batch_size(current, candidate_bytes) > CONTROL_APPLIED_MAX_BATCH_BYTES:
            current.pop()
            batches.append(_batch(current))
            current = [prepared.value]
            current_bytes = prepared.serialized_bytes
        else:
            current_bytes = candidate_bytes
        if _batch_size(current, current_bytes) > CONTROL_APPLIED_MAX_BATCH_BYTES:
            raise ValueError("one applied-control audit item exceeds the realtime batch limit")
    if current:
        batches.append(_batch(current))
    return tuple(batches)


def drain_control_applied_batch(
    subscription: ScopedControlAuditSubscription,
    pending: PreparedControlAppliedItem | None = None,
) -> ControlAppliedDrain:
    """Prepare at most one batch, carrying at most one already-drained item."""

    current: list[dict[str, object]] = []
    current_bytes = 0
    if pending is not None:
        current.append(pending.value)
        current_bytes = pending.serialized_bytes
    closed = False
    for _index in range(CONTROL_APPLIED_MAX_DRAIN_ITEMS):
        try:
            item = subscription.get(0.0)
        except TimeoutError:
            break
        except ControlAuditSubscriptionClosedError:
            closed = True
            break
        prepared = _prepare_control_applied_item(item)
        candidate_bytes = current_bytes + prepared.serialized_bytes
        current.append(prepared.value)
        if len(current) > 1 and _batch_size(current, candidate_bytes) > CONTROL_APPLIED_MAX_BATCH_BYTES:
            current.pop()
            return ControlAppliedDrain(_batch(current), prepared, closed)
        current_bytes = candidate_bytes
        if _batch_size(current, current_bytes) > CONTROL_APPLIED_MAX_BATCH_BYTES:
            raise ValueError("one applied-control audit item exceeds the realtime batch limit")
    return ControlAppliedDrain(_batch(current) if current else None, None, closed)


def control_applied_item_tick(item: ControlAppliedItem) -> int | None:
    if isinstance(item, ControlAuditGap):
        return item.last_tick
    return item.sim_tick


def control_applied_item_sim_time(item: ControlAppliedItem) -> float | None:
    if isinstance(item, ControlAuditGap):
        return None
    return item.sim_time_s


def _control_applied_item(item: ControlAppliedItem) -> dict[str, object]:
    if isinstance(item, ControlAuditGap):
        return {
            "schema": item.schema_version,
            "kind": "gap",
            "stream_id": item.stream_id,
            "reason": item.reason,
            "first_source_sequence": item.first_source_sequence,
            "last_source_sequence": item.last_source_sequence,
            "first_record_sequence": item.first_record_sequence,
            "last_record_sequence": item.last_record_sequence,
            "generation": item.generation,
            "first_tick": item.first_tick,
            "last_tick": item.last_tick,
            "item_count": item.item_count,
            "byte_count": item.byte_count,
        }
    if item.kind is not ControlAuditKind.APPLIED_FRAME or not isinstance(item.payload, AppliedControlFrame):
        raise TypeError("control_applied requires APPLIED_FRAME audit envelopes")
    # The canonical encoder enforces the Core codec byte bound; the mapping is
    # retained so the realtime payload stays native JSON rather than nested text.
    encode_applied_frame(item.payload, max_serialized_bytes=CONTROL_APPLIED_MAX_ITEM_BYTES)
    return {
        "schema": item.schema_version,
        "kind": item.kind.value,
        "sequence": item.sequence,
        "record_sequence": item.record_sequence,
        "generation": item.generation,
        "sim_tick": item.sim_tick,
        "sim_time_s": item.sim_time_s,
        "received_monotonic_ns": item.received_monotonic_ns,
        "estimated_size_bytes": item.estimated_size_bytes,
        "payload": applied_frame_to_dict(item.payload),
    }


def _prepare_control_applied_item(item: ControlAppliedItem) -> PreparedControlAppliedItem:
    value = _control_applied_item(item)
    return PreparedControlAppliedItem(value, _json_size(value))


def _batch(items: list[dict[str, object]]) -> dict[str, object]:
    first = items[0]
    last = items[-1]
    return {
        "schema": CONTROL_APPLIED_BATCH_SCHEMA,
        "items": list(items),
        "first_source_sequence": _first_source_sequence(first),
        "last_source_sequence": _last_source_sequence(last),
        "item_count": len(items),
    }


def _batch_size(items: list[dict[str, object]], item_bytes: int) -> int:
    metadata = {
        "schema": CONTROL_APPLIED_BATCH_SCHEMA,
        "items": [],
        "first_source_sequence": _first_source_sequence(items[0]),
        "last_source_sequence": _last_source_sequence(items[-1]),
        "item_count": len(items),
    }
    return _json_size(metadata) + item_bytes + max(0, len(items) - 1)


def _first_source_sequence(item: dict[str, object]) -> object:
    return item["first_source_sequence"] if item["kind"] == "gap" else item["sequence"]


def _last_source_sequence(item: dict[str, object]) -> object:
    return item["last_source_sequence"] if item["kind"] == "gap" else item["sequence"]


def _json_size(value: object) -> int:
    return len(
        json.dumps(
            value,
            ensure_ascii=False,
            allow_nan=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
    )


__all__ = (
    "CONTROL_APPLIED_BATCH_SCHEMA",
    "CONTROL_APPLIED_CAPACITY",
    "CONTROL_APPLIED_MAX_BATCH_BYTES",
    "CONTROL_APPLIED_MAX_DRAIN_ITEMS",
    "CONTROL_APPLIED_MAX_ITEM_BYTES",
    "ControlAppliedDrain",
    "PreparedControlAppliedItem",
    "control_applied_batches",
    "control_applied_item_sim_time",
    "control_applied_item_tick",
    "drain_control_applied",
    "drain_control_applied_batch",
)
