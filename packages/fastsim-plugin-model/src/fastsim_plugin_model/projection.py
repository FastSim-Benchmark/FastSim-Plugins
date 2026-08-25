"""Host-only canonical Observation projection and intent lowering."""

from __future__ import annotations

from fastsim.control import (
    ChunkExecutionPolicy,
    CompletionPolicy,
    ControlContext,
    IdlePolicy,
    IdlePolicyKind,
    PreemptionPolicy,
    TerminalPolicy,
    WorldChangePolicy,
)
from fastsim_control_producer import CandidateFrame, ControlCandidate, TrackCandidate
from fastsim_control_source_spi import (
    ControlIntentBatch,
    IntentExecutionHints,
    ObservationChannel,
    ObservationView,
)


def project_observation_view(
    context: ControlContext,
    *,
    required_channels: tuple[str, ...],
    optional_channels: tuple[str, ...] = (),
) -> ObservationView:
    """Project only adapter-declared channels from one authorized context."""

    if not isinstance(context, ControlContext):
        raise TypeError("model observation projection requires ControlContext")
    selected = tuple(dict.fromkeys((*required_channels, *optional_channels)))
    samples = context.observation.values
    missing = tuple(channel for channel in required_channels if channel not in samples)
    if missing:
        raise ValueError(f"required model observation channels are absent: {', '.join(missing)}")
    channels: dict[str, ObservationChannel] = {}
    for key in selected:
        sample = samples.get(key)
        if sample is None:
            continue
        channels[key] = ObservationChannel(
            key=key,
            entity_id=sample.entity_id.value,
            schema=sample.schema,
            schema_version=sample.schema_version,
            shape=sample.shape,
            dtype=sample.dtype,
            unit=sample.unit,
            frame=sample.frame,
            provider=sample.provider,
            provider_version=sample.provider_version,
            freshness=sample.freshness.value,
            age_ticks=sample.age_ticks,
            value=sample.value,
            provenance=sample.provenance,
            error_code=sample.error_code,
            error_message=sample.error_message,
        )
    observation = context.observation
    return ObservationView(
        run_id=context.run_id,
        generation=context.generation,
        sim_tick=observation.sim_tick,
        sim_time_s=observation.sim_time_s,
        sequence=observation.sequence,
        captured_monotonic_ns=observation.captured_monotonic_ns,
        observation_id=context.observation_ref.observation_id,
        channels=channels,
    )


def lower_intent_batch(
    batch: ControlIntentBatch,
    *,
    basis: ControlContext,
    producer: str,
    producer_version: str,
) -> ControlCandidate:
    """Lower unprivileged source intents without granting session authority."""

    if not isinstance(batch, ControlIntentBatch) or not isinstance(basis, ControlContext):
        raise TypeError("model intent lowering requires canonical batch and ControlContext")
    expected = (basis.run_id, basis.generation, basis.observation_ref.observation_id)
    actual = (batch.run_id, batch.generation, batch.observation_id)
    if actual != expected:
        raise ValueError("model intent batch differs from its canonical observation basis")
    hints = batch.intents[0].execution
    if any(intent.execution != hints for intent in batch.intents[1:]):
        raise ValueError("all intents in one canonical chunk must use identical execution hints")
    execution = _execution_policy(hints)
    tracks = tuple(
        TrackCandidate(
            track_id=intent.intent_id,
            binding_role=intent.binding_role,
            resource_group=intent.resource_group,
            controller_id=intent.controller_id,
            command_space_id=intent.command_space_id,
            frames=tuple(
                CandidateFrame(
                    time_from_start_s=frame.time_from_start_s,
                    values=frame.values,
                    units=frame.units,
                    frame=frame.frame,
                )
                for frame in intent.frames
            ),
            interpolation=intent.interpolation,
            semantics=intent.semantics,
        )
        for intent in batch.intents
    )
    details: dict[str, object] = dict(batch.details)
    details["intent_schema"] = batch.schema_version
    return ControlCandidate(
        candidate_id=batch.batch_id,
        basis=basis,
        tracks=tracks,
        producer=producer,
        producer_version=producer_version,
        produced_at_monotonic_ns=batch.produced_at_monotonic_ns,
        execution=execution,
        details=details,
    )


def _execution_policy(hints: IntentExecutionHints) -> ChunkExecutionPolicy:
    return ChunkExecutionPolicy(
        completion=CompletionPolicy(hints.completion),
        world_change=WorldChangePolicy(hints.world_change),
        preemption=PreemptionPolicy(hints.preemption),
        terminal=TerminalPolicy(hints.terminal),
        idle=IdlePolicy(
            kind=IdlePolicyKind(hints.idle),
            continue_valid_for_sim_s=hints.continue_valid_for_sim_s,
        ),
        duration_s=hints.duration_s,
    )


__all__ = ("lower_intent_batch", "project_observation_view")
