"""Strict prepare-time reconstruction of Core fluid replay envelopes."""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any, cast

from ._contract import (
    FLUID_AUDIT_SCHEMA_ID,
    FLUID_EMISSION_KIND,
    FLUID_EMISSION_MEDIA_TYPE,
    FLUID_EMISSION_PAYLOAD_CODEC,
    FLUID_EMISSION_SCHEMA_ID,
    FLUID_EMISSION_STREAM_ID,
)
from .errors import ReplayCompatibilityError, ReplayInputError
from .offline import ReplayReader

_BATCH_FIELDS = frozenset(
    {
        "emitter_id",
        "first_particle_index",
        "fluid_id",
        "gravity_m_s2",
        "inherited_velocity_m_s",
        "minimum_separation_m",
        "outlet_direction",
        "outlet_position_m",
        "particle_count",
        "rate_particles_s",
        "schema_version",
        "seed",
        "sequence_offset",
        "speed_m_s",
        "spread_radius_m",
        "spray_half_angle_rad",
    }
)
_VECTOR_FIELDS = (
    "gravity_m_s2",
    "inherited_velocity_m_s",
    "outlet_direction",
    "outlet_position_m",
)


def load_fluid_schedule(reader: ReplayReader) -> tuple[object, ...] | None:
    """Return exact Core envelopes, or ``None`` for legacy recordings."""

    stream = next((item for item in reader.streams if item.stream_id == FLUID_EMISSION_STREAM_ID), None)
    if stream is None:
        return None
    contract = (
        stream.record_schema_id,
        stream.media_type,
        stream.payload_codec,
        stream.attributes.get("kind"),
        stream.required,
    )
    expected = (
        FLUID_EMISSION_SCHEMA_ID,
        FLUID_EMISSION_MEDIA_TYPE,
        FLUID_EMISSION_PAYLOAD_CODEC,
        FLUID_EMISSION_KIND,
        True,
    )
    if contract != expected:
        raise ReplayInputError("fluid emission stream definition differs from the frozen Replay v1 contract")

    try:
        from fastsim.runtime import FluidAuditEnvelope, FluidEmissionBatch
    except ImportError as error:
        raise ReplayCompatibilityError(
            "fluid emission Replay requires a FastSim Core with public fluid replay contracts"
        ) from error

    run_id = reader.manifest.get("run_id")
    if type(run_id) is not str or not run_id:
        raise ReplayInputError("fluid emission recording manifest has no valid run_id")

    envelopes: list[object] = []
    generation: int | None = None
    previous_record_sequence = 0
    for expected_sequence, record in enumerate(reader.iter_records(FLUID_EMISSION_STREAM_ID), 1):
        ref = record.ref
        if ref.source_sequence != expected_sequence:
            raise ReplayInputError("fluid audit sequence is not contiguous from one")
        if ref.record_sequence <= previous_record_sequence:
            raise ReplayInputError("fluid record sequence is not strictly increasing")
        if ref.tick is None or ref.tick <= 0:
            raise ReplayInputError("fluid emission target tick must be positive")
        if ref.sim_time_s is None or not math.isfinite(ref.sim_time_s) or ref.sim_time_s < 0.0:
            raise ReplayInputError("fluid emission record has no valid simulation time")
        if generation is None:
            generation = ref.generation
        elif ref.generation != generation:
            raise ReplayInputError("fluid emission records span multiple generations")
        attributes = record.metadata.get("attributes")
        if not isinstance(attributes, Mapping) or frozenset(attributes) != {
            "audit_schema_version",
            "estimated_size_bytes",
        }:
            raise ReplayInputError("fluid emission record has no attributes mapping")
        if attributes.get("audit_schema_version") != FLUID_AUDIT_SCHEMA_ID:
            raise ReplayInputError("fluid emission record has an incompatible audit schema")
        estimated_size_bytes = attributes.get("estimated_size_bytes")
        if type(estimated_size_bytes) is not int or estimated_size_bytes < 1:
            raise ReplayInputError("fluid emission record has no valid estimated_size_bytes")
        payload = _batch_payload(record.decoded)
        try:
            payload.pop("schema_version")
            batch = FluidEmissionBatch(**payload)
            envelope = FluidAuditEnvelope(
                sequence=ref.source_sequence,
                record_sequence=ref.record_sequence,
                run_id=run_id,
                generation=ref.generation,
                sim_tick=ref.tick,
                sim_time_s=ref.sim_time_s,
                payload=batch,
                estimated_size_bytes=estimated_size_bytes,
            )
        except (TypeError, ValueError) as error:
            raise ReplayInputError(
                f"invalid fluid emission batch at record sequence {ref.record_sequence}"
            ) from error
        envelopes.append(envelope)
        previous_record_sequence = ref.record_sequence
    return tuple(envelopes)


def _batch_payload(value: object) -> dict[str, Any]:
    if not isinstance(value, Mapping) or frozenset(value) != _BATCH_FIELDS:
        raise ReplayInputError("fluid emission payload fields differ from the frozen batch contract")
    if value.get("schema_version") != FLUID_EMISSION_SCHEMA_ID:
        raise ReplayInputError("fluid emission payload has an incompatible schema")
    result = dict(cast(Mapping[str, Any], value))
    for field in _VECTOR_FIELDS:
        vector = result[field]
        if not isinstance(vector, tuple | list) or len(vector) != 3:
            raise ReplayInputError(f"fluid emission {field} must be a three-vector")
        result[field] = tuple(vector)
    return result


__all__ = ("load_fluid_schedule",)
