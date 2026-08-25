from __future__ import annotations

from types import SimpleNamespace

from fastsim.application.services import _EventJournal
from fastsim.runtime import (
    BackendTick,
    RecordingCaptureContext,
    RecordingSource,
    RuntimeKernel,
)


class _Backend:
    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        return BackendTick(1, 0.01)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        raise AssertionError(f"unexpected observation read: {entity_id}:{provider_key}")

    def close(self) -> None:
        return None


def test_real_core_atomic_bootstrap_starts_at_one_and_includes_pre_subscription_event() -> None:
    run_id = "record-plugin-bootstrap-boundary"
    capture = RecordingCaptureContext(
        run_id,
        {RecordingSource.LIFECYCLE, RecordingSource.PLUGIN_EVENT},
    )
    runtime = RuntimeKernel(
        SimpleNamespace(runtime={"seed": 1, "physics_hz": 100.0}),
        _Backend(),
        run_id=run_id,
        record_sequence_allocator=capture.allocator_for(RecordingSource.LIFECYCLE),
        observation_record_sequence_allocator=None,
    )
    event_journal = _EventJournal(
        run_id=run_id,
        plan_digest="a" * 64,
        capacity=64,
        committed=lambda: None,
        record_sequence_allocator=capture.allocator_for(RecordingSource.PLUGIN_EVENT),
    )
    lifecycle_subscription = None
    event_subscription = None
    try:
        runtime.prepare(timeout=2.0)
        lifecycle_count = len(runtime.event_history)
        assert lifecycle_count > 0
        event_journal.publish(
            instance="pre-record-producer",
            topic="ready",
            payload={"published_before_record_prepare": True},
        )
        last_before_subscription = capture.last_sequence

        lifecycle_subscription = runtime.subscribe_events(
            capacity=64,
            replay_history=True,
            from_record_sequence=1,
        )
        event_subscription = event_journal.subscribe(
            64,
            4096,
            "fail_run",
            (),
            replay_history=True,
            from_record_sequence=1,
        )

        lifecycle_sequences = [
            lifecycle_subscription.get(0).record_sequence for _ in range(lifecycle_count)
        ]
        early_event = event_subscription.get(0)
        combined = sorted((*lifecycle_sequences, early_event.record_sequence))
    finally:
        if lifecycle_subscription is not None:
            lifecycle_subscription.close()
        if event_subscription is not None:
            event_subscription.close()
        runtime.close(timeout=2.0)

    assert early_event.payload["published_before_record_prepare"] is True
    assert combined[0] == 1
    assert combined == list(range(1, last_before_subscription + 1))
