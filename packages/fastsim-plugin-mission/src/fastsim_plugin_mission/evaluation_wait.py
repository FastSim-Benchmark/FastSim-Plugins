"""Blueprint evaluation port with bounded public publication notifications."""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Callable
from typing import Protocol, TypeAlias

from fastsim.api.scene import SceneDelta, SceneDeltaKind, SceneQueryError, SceneQueryService
from fastsim.api.services import ScopedObservationService
from fastsim.plugins import PluginServiceAccessError
from fastsim.runtime import ObservationGenerationBarrier, ObservationSnapshot, SubscriptionOverflowPolicy

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.models import EvaluationError, EvaluationReadError, EvidenceStamp
from fastsim_plugin_mission.evaluation.service import EvaluationService, EvaluationSource
from fastsim_plugin_mission.evaluation_scene import SceneQueryEvaluationSource

_Notification: TypeAlias = SceneDelta | ObservationSnapshot | ObservationGenerationBarrier


class _Subscription(Protocol):
    @property
    def closed(self) -> bool: ...

    @property
    def dropped(self) -> int: ...

    async def get_async(self, timeout: float | None = None) -> _Notification: ...

    def close(self) -> None: ...


def _fail(code: str, message: str, evidence: EvidenceStamp | None = None) -> EvaluationReadError:
    return EvaluationReadError(EvaluationError(code, message), evidence)


def _check_stream(subscription: _Subscription) -> None:
    if subscription.dropped:
        raise _fail("EVIDENCE_STREAM_GAP", "publication subscription dropped observations")
    if subscription.closed:
        raise _fail("EVIDENCE_STREAM_CLOSED", "publication subscription closed before new evidence arrived")


def _advanced(after: EvidenceStamp, current: EvidenceStamp) -> bool:
    if after.run_id != current.run_id:
        raise _fail("RUN_CHANGED", "wait crossed an execution boundary", current)
    if after.generation != current.generation:
        raise _fail("GENERATION_CHANGED", "wait crossed a reset/restore boundary", current)
    if any(
        getattr(current, field) < getattr(after, field)
        for field in ("sequence", "sim_tick", "sim_time_s", "world_revision", "catalog_revision", "attachment_revision")
    ):
        raise _fail("EVIDENCE_REGRESSION", "wait observed a publication older than its starting evidence", current)
    if current.sequence == after.sequence and current != after:
        raise _fail("EVIDENCE_CONFLICT", "one sequence must identify one immutable publication", current)
    return current.sim_tick > after.sim_tick and current.sequence > after.sequence


class SceneQueryEvidencePort:
    """Use notifications only to wake a fresh SceneQuery metric read.

    ``observations`` supplies committed tick notifications, even if channel
    payloads are empty or the scene is stationary. Without it, scene deltas
    notify changes only and cannot establish consecutive-tick stability.
    Latest SceneQuery reads can skip ticks; the Blueprint runtime must reset
    its consecutive-tick count when evidence is not adjacent.
    """

    def __init__(
        self,
        scene_query: SceneQueryService,
        *,
        observations: ScopedObservationService | None = None,
        max_age_s: float = 0.25,
        expected_run_id: str | None = None,
        expected_generation: int | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        source = SceneQueryEvaluationSource(
            scene_query,
            max_age_s=max_age_s,
            expected_run_id=expected_run_id,
            expected_generation=expected_generation,
            clock_ns=clock_ns,
        )
        self.source: EvaluationSource = source
        self._scene_query = scene_query
        self._observations = observations
        self._max_age_s = max_age_s
        self._expected_run_id = expected_run_id
        self._clock_ns = clock_ns

    @property
    def supports_tick_notifications(self) -> bool:
        return self._observations is not None

    async def next_evidence(
        self, after: EvidenceStamp, timeout_s: float, *, on_ready: Callable[[], None] | None = None,
    ) -> None:
        """Wait without advancing physics, polling state, or opening control.

        Subscribe before checking current state so changes between the previous
        metric read and subscription creation cannot be lost. Each wait owns
        and closes its subscription on success, failure, timeout or cancellation.
        ``on_ready`` acknowledges an open subscription before the first await;
        it does not claim the next metric sample has already been read.
        """
        if type(after) is not EvidenceStamp:
            raise TypeError("after must be an exact EvidenceStamp")
        if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("timeout_s must be finite and non-negative")
        if timeout_s == 0:
            raise TimeoutError("evaluation evidence deadline expired")
        if on_ready is not None and not callable(on_ready):
            raise TypeError("on_ready must be callable")
        deadline = asyncio.get_running_loop().time() + timeout_s
        try:
            subscription: _Subscription = (
                self._scene_query.subscribe(capacity=16)
                if self._observations is None
                else self._observations.subscribe(capacity=16, overflow=SubscriptionOverflowPolicy.DISCONNECT)
            )
        except (SceneQueryError, PluginServiceAccessError) as error:
            raise _fail("EVIDENCE_STREAM_UNAVAILABLE", str(error)) from error
        try:
            async with asyncio.timeout_at(deadline):
                _check_stream(subscription)
                if on_ready is not None:
                    on_ready()
                try:
                    current = await self.source.snapshot()
                except EvaluationReadError as error:
                    if error.error.code not in {"EVIDENCE_STALE", "STATE_UNAVAILABLE"}:
                        raise
                else:
                    if _advanced(after, current.evidence):
                        return
                while True:
                    _check_stream(subscription)
                    remaining = deadline - asyncio.get_running_loop().time()
                    if remaining <= 0:
                        raise TimeoutError("evaluation evidence deadline expired")
                    try:
                        item = await subscription.get_async(timeout=remaining)
                    except (SceneQueryError, PluginServiceAccessError) as error:
                        raise _fail("EVIDENCE_STREAM_UNAVAILABLE", str(error)) from error
                    except RuntimeError as error:
                        # Public observation subscriptions signal closure with
                        # RuntimeError. Do not hide unrelated provider failures.
                        if not subscription.closed:
                            raise
                        raise _fail("EVIDENCE_STREAM_CLOSED", "publication subscription closed") from error
                    if type(item) not in (SceneDelta, ObservationSnapshot, ObservationGenerationBarrier):
                        raise _fail("EVIDENCE_STREAM_INVALID", "notification is not a public publication value")
                    if item.run_id != after.run_id:
                        raise _fail("RUN_CHANGED", "publication notification belongs to another execution")
                    if item.generation != after.generation or type(item) is ObservationGenerationBarrier:
                        raise _fail("GENERATION_CHANGED", "publication notification crossed a reset/restore boundary")
                    if type(item) is SceneDelta and (item.kind is SceneDeltaKind.RESYNC or item.resync_required):
                        raise _fail("EVIDENCE_STREAM_GAP", "scene publication requires resynchronization")
                    _check_stream(subscription)
                    # The notification envelope is a wake-up hint, never a
                    # metric sample. Read the complete authoritative facts.
                    try:
                        current = await self.source.snapshot()
                    except EvaluationReadError as error:
                        if error.error.code not in {"EVIDENCE_STALE", "STATE_UNAVAILABLE"}:
                            raise
                        # A stale publication is only a wake-up hint. Keep the
                        # subscription open for another committed publication.
                        continue
                    if _advanced(after, current.evidence):
                        return
        finally:
            subscription.close()


class SceneQueryEvaluationPort(SceneQueryEvidencePort, EvaluationService):
    """Metric execution and notifications share one fenced evidence source."""

    def __init__(
        self, program: EvaluationProgram, scene_query: SceneQueryService, *,
        observations: ScopedObservationService | None = None, max_age_s: float = 0.25,
        expected_run_id: str | None = None, expected_generation: int | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        SceneQueryEvidencePort.__init__(
            self, scene_query, observations=observations, max_age_s=max_age_s,
            expected_run_id=expected_run_id, expected_generation=expected_generation, clock_ns=clock_ns,
        )
        EvaluationService.__init__(self, program, self.source)

    def after_restore(self, generation: int) -> SceneQueryEvaluationPort:
        """Create a fresh evidence source after an explicitly settled world restore."""
        return SceneQueryEvaluationPort(
            self.program, self._scene_query, observations=self._observations, max_age_s=self._max_age_s,
            expected_run_id=self._expected_run_id, expected_generation=generation, clock_ns=self._clock_ns,
        )

__all__ = ["SceneQueryEvaluationPort", "SceneQueryEvidencePort"]
