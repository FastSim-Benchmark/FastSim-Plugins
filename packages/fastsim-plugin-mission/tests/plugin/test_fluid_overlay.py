from __future__ import annotations

import asyncio
import threading
import time
from dataclasses import dataclass, field, replace
from types import SimpleNamespace

import pytest
from fastsim.api.visualization import (
    VisualizationClearResult,
    VisualizationPublishResult,
    VisualizationService,
)

import fastsim_plugin_mission._fluid_overlay as overlay_module
from fastsim_plugin_mission._fluid_overlay import (
    MissionVisualizationOverlayAdmission,
    MissionVisualizationOverlayTail,
    VisualizationOverlayErrorCode,
    VisualizationOverlayExecutionError,
    admit_visualization_overlay_effect,
)
from fastsim_plugin_mission._fluid_tail import MissionFluidAuthorization, MissionFluidCaptureEvidence
from fastsim_plugin_mission.task.effects import (
    FluidCompletionBudget,
    FluidEffectRenderer,
    FluidEffectVerification,
    FluidSource,
    FluidSourceKind,
    VisualFillEffect,
)


@dataclass
class _Clock:
    now: float = 0.0
    waits: list[float] = field(default_factory=list)

    def monotonic(self) -> float:
        return self.now

    async def wait(self, delay_s: float) -> None:
        self.waits.append(delay_s)
        self.now += delay_s


@dataclass
class _BlockingClock:
    entered: asyncio.Event = field(default_factory=asyncio.Event)

    def monotonic(self) -> float:
        return 0.0

    async def wait(self, delay_s: float) -> None:
        assert delay_s > 0.0
        self.entered.set()
        await asyncio.Event().wait()


@dataclass
class _VisualizationBackend:
    publish_result: VisualizationPublishResult = field(
        default_factory=lambda: VisualizationPublishResult(
            run_id="run-fill",
            generation=4,
            sim_tick=21,
            sim_time_s=0.21,
            accepted_count=1,
            dropped_count=0,
            active_count=1,
        )
    )
    clear_result: VisualizationClearResult = field(
        default_factory=lambda: VisualizationClearResult(
            run_id="run-fill",
            generation=4,
            sim_tick=22,
            sim_time_s=0.22,
            cleared_count=1,
        )
    )
    fail_publish: bool = False
    block_clear: bool = False
    published: list[tuple[tuple[object, ...], str | None, int | None, float | None]] = field(default_factory=list)
    cleared: list[tuple[str | None, str | None, str | None, int | None, float | None]] = field(default_factory=list)
    clear_entered: threading.Event = field(default_factory=threading.Event)
    clear_release: threading.Event = field(default_factory=threading.Event)

    def publish(self, primitives, event_id, expected_generation, deadline):
        self.published.append((primitives, event_id, expected_generation, deadline))
        if self.fail_publish:
            raise RuntimeError("injected visualization publish failure")
        return self.publish_result

    def clear(self, layer, group, primitive_id, expected_generation, deadline):
        self.cleared.append((layer, group, primitive_id, expected_generation, deadline))
        self.clear_entered.set()
        if self.block_clear and not self.clear_release.wait(timeout=2.0):
            raise RuntimeError("test did not release visualization clear")
        return self.clear_result


def _effect() -> VisualFillEffect:
    return VisualFillEffect(
        verification=FluidEffectVerification.VISUAL_ONLY,
        renderer=FluidEffectRenderer.VISUALIZATION_OVERLAY,
        source=FluidSource(
            kind=FluidSourceKind.ENTITY,
            entity_alias="faucet",
            position_m=(0.0, 0.0, -0.02),
            direction=(0.0, 0.0, -1.0),
        ),
        fluid_id="water",
        rate_ml_s=40.0,
        completion=FluidCompletionBudget(volume_ml=20.0),
        speed_m_s=1.2,
        spread_radius_m=0.008,
        spray_half_angle_deg=6.0,
        seed=23,
    )


def _capture() -> MissionFluidCaptureEvidence:
    return MissionFluidCaptureEvidence(
        capture_id="capture-fluid",
        run_id="run-fill",
        generation=4,
        sim_tick=20,
        source_entity_id="objects.faucet",
        source_link_name=None,
        source_frame_id="frame.objects.faucet",
    )


def _acquire(
    *,
    evidence: MissionFluidCaptureEvidence | None = None,
    timeline: list[str] | None = None,
):
    async def acquire() -> MissionFluidAuthorization:
        if timeline is not None:
            timeline.append("capture.acquired")

        async def close() -> None:
            if timeline is not None:
                timeline.append("capture.closed")

        return MissionFluidAuthorization(evidence=_capture() if evidence is None else evidence, close=close)

    return acquire


def _tail(
    backend: _VisualizationBackend,
    events: list[tuple[str, dict[str, object]]],
    *,
    clock: _Clock | _BlockingClock | None = None,
) -> MissionVisualizationOverlayTail:
    service = VisualizationService(backend.publish, backend.clear)
    return MissionVisualizationOverlayTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        clock=clock,
    )


async def _execute(tail: MissionVisualizationOverlayTail):
    effect = _effect()
    return await tail.execute(
        _admission(effect),
        motion_ordinal=2,
        acquire_authorization=_acquire(),
    )


def _admission(
    effect: VisualFillEffect | None = None,
    *,
    motion_name: str = "dispense",
    operation_scope: str = "run-fill:mission:0004:emit-water",
    timeout_s: float = 1.0,
) -> MissionVisualizationOverlayAdmission:
    return admit_visualization_overlay_effect(
        _effect() if effect is None else effect,
        action_name="emit-water",
        action_ordinal=4,
        motion_name=motion_name,
        operation_scope=operation_scope,
        entity_aliases={"faucet": "objects.faucet"},
        timeout_s=timeout_s,
    )


@pytest.mark.asyncio
async def test_overlay_publishes_holds_and_clears_strict_public_visual_evidence() -> None:
    backend = _VisualizationBackend()
    clock = _Clock()
    events: list[tuple[str, dict[str, object]]] = []
    tail = _tail(backend, events, clock=clock)
    before = time.monotonic()

    receipt = await _execute(tail)

    after = time.monotonic()
    assert [topic for topic, _ in events] == [
        "mission.liquid.requested",
        "mission.liquid.started",
        "mission.liquid.settled",
    ]
    requested, started, settled = (payload for _, payload in events)
    identity_fields = (
        "renderer",
        "evidence_mode",
        "motion",
        "ordinal",
        "operation_id",
        "request_sha256",
        "fluid_label",
        "source_entity_id",
        "source_frame_id",
        "capture_id",
        "capture_run_id",
        "capture_generation",
        "capture_sim_tick",
    )
    for field_name in identity_fields:
        assert requested[field_name] == started[field_name] == settled[field_name]
    assert settled["renderer"] == "visualization_overlay"
    assert settled["evidence_mode"] == "visualization_overlay"
    assert settled["motion"] == "dispense"
    assert settled["ordinal"] == 2
    assert settled["fluid_label"] == "water"
    assert settled["claims_particle_state"] is False
    assert settled["claims_reservoir_state"] is False
    assert settled["claims_received_volume"] is False
    assert started["overlay_publish_run_id"] == "run-fill"
    assert started["overlay_publish_generation"] == 4
    assert started["overlay_publish_sim_tick"] == 21
    assert started["overlay_publish_accepted_count"] == 1
    assert started["overlay_publish_dropped_count"] == 0
    assert started["overlay_publish_active_count"] == 1
    assert started["overlay_publish_budget_exceeded"] is False
    assert started["overlay_publish_sink_failures"] == ()
    assert settled["overlay_clear_generation"] == 4
    assert settled["overlay_clear_sim_tick"] == 22
    assert settled["overlay_clear_cleared_count"] == 1
    forbidden = {
        "attachment_id",
        "attachment_revision",
        "emitted_particles",
        "emitted_volume_ml",
        "received_volume_ml",
        "receiver_alias",
        "receiver_entity_id",
        "reservoir_id",
        "robot_entity_id",
    }
    assert all(not forbidden.intersection(payload) for _, payload in events)

    primitives, event_id, expected_generation, publish_deadline = backend.published[0]
    assert len(primitives) == 1
    assert receipt.visual_sample_count == 16
    primitive = primitives[0]
    assert primitive.vertex_count == receipt.visual_sample_count
    assert primitive.metadata["fastsim.frame_id"] == "frame.objects.faucet"
    assert primitive.metadata["operation_id"] == receipt.operation_id
    assert primitive.metadata["request_sha256"] == receipt.digest_sha256
    assert event_id == receipt.operation_id
    assert expected_generation == 4
    layer, group, primitive_id, clear_generation, clear_deadline = backend.cleared[0]
    assert (layer, group, primitive_id) == primitive.key
    assert clear_generation == 4
    assert publish_deadline is not None and before < publish_deadline <= after + 1.0
    assert clear_deadline is not None and before < clear_deadline <= after + 1.0
    assert clock.waits == [0.5]


@pytest.mark.asyncio
async def test_overlay_execution_reuses_the_admitted_plan_without_recompiling(monkeypatch) -> None:
    backend = _VisualizationBackend()
    admission = _admission()
    operation_id = admission.plan.operation_id

    def reject_recompile(*args, **kwargs):
        raise AssertionError((args, kwargs))

    monkeypatch.setattr(overlay_module, "compile_visualization_overlay_effect", reject_recompile)

    receipt = await _tail(backend, [], clock=_Clock()).execute(
        admission,
        motion_ordinal=2,
        acquire_authorization=_acquire(),
    )

    assert receipt.operation_id == operation_id
    assert backend.published[0][1] == operation_id


@pytest.mark.asyncio
async def test_overlay_rejects_lossy_publish_and_still_clears_the_exact_key() -> None:
    backend = _VisualizationBackend(
        publish_result=replace(
            _VisualizationBackend().publish_result,
            accepted_count=0,
            dropped_count=1,
            active_count=0,
        ),
        clear_result=replace(_VisualizationBackend().clear_result, cleared_count=0),
    )
    events: list[tuple[str, dict[str, object]]] = []

    with pytest.raises(VisualizationOverlayExecutionError) as caught:
        await _execute(_tail(backend, events, clock=_Clock()))

    assert caught.value.code is VisualizationOverlayErrorCode.INVALID_RECEIPT
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.failed"
    assert events[-1][1]["motion"] == "dispense"
    assert events[-1][1]["ordinal"] == 2
    assert events[-1][1]["cleanup_verified"] is True
    assert events[-1][1]["overlay_publish_dropped_count"] == 1
    assert events[-1][1]["overlay_clear_cleared_count"] == 0


@pytest.mark.asyncio
async def test_overlay_spray_angle_expands_the_bounded_point_stream() -> None:
    spread_backend = _VisualizationBackend()
    straight_backend = _VisualizationBackend()
    spread_tail = _tail(spread_backend, [], clock=_Clock())
    straight_tail = _tail(straight_backend, [], clock=_Clock())

    await _execute(spread_tail)
    straight_effect = replace(_effect(), spray_half_angle_deg=0.0)
    await straight_tail.execute(
        _admission(
            straight_effect,
            operation_scope="run-fill:mission:0004:emit-water-straight",
        ),
        motion_ordinal=2,
        acquire_authorization=_acquire(),
    )

    spread_points = spread_backend.published[0][0][0].geometry_m.nested()[0]
    straight_points = straight_backend.published[0][0][0].geometry_m.nested()[0]
    spread_radius = (spread_points[-1][0] ** 2 + spread_points[-1][1] ** 2) ** 0.5
    straight_radius = (straight_points[-1][0] ** 2 + straight_points[-1][1] ** 2) ** 0.5
    assert spread_radius > straight_radius
    assert spread_radius <= 1.0


@pytest.mark.asyncio
async def test_overlay_rejects_capture_for_a_different_source_without_publishing() -> None:
    backend = _VisualizationBackend()
    events: list[tuple[str, dict[str, object]]] = []
    timeline: list[str] = []

    with pytest.raises(ValueError, match="capture source differs"):
        await _tail(backend, events, clock=_Clock()).execute(
            _admission(),
            motion_ordinal=2,
            acquire_authorization=_acquire(
                evidence=replace(_capture(), source_entity_id="objects.other_faucet"),
                timeline=timeline,
            ),
        )

    assert backend.published == []
    assert backend.cleared == []
    assert timeline == ["capture.acquired", "capture.closed"]
    assert events[-1][0] == "mission.liquid.failed"


@pytest.mark.asyncio
async def test_overlay_reports_public_publish_service_failure_after_verified_cleanup() -> None:
    backend = _VisualizationBackend(fail_publish=True)
    events: list[tuple[str, dict[str, object]]] = []

    with pytest.raises(VisualizationOverlayExecutionError) as caught:
        await _execute(_tail(backend, events, clock=_Clock()))

    assert caught.value.code is VisualizationOverlayErrorCode.SERVICE_FAILURE
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.failed"
    assert events[-1][1]["error_code"] == "service_failure"
    assert events[-1][1]["cleanup_verified"] is True


@pytest.mark.asyncio
async def test_overlay_rejects_impossible_multi_clear_after_publish_failure() -> None:
    backend = _VisualizationBackend(
        fail_publish=True,
        clear_result=replace(_VisualizationBackend().clear_result, cleared_count=2),
    )
    events: list[tuple[str, dict[str, object]]] = []

    with pytest.raises(VisualizationOverlayExecutionError) as caught:
        await _execute(_tail(backend, events, clock=_Clock()))

    assert caught.value.code is VisualizationOverlayErrorCode.SERVICE_FAILURE
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.settlement_unknown"
    assert events[-1][1]["motion"] == "dispense"
    assert events[-1][1]["ordinal"] == 2
    assert events[-1][1]["cleanup_verified"] is False
    assert "overlay_clear_cleared_count" not in events[-1][1]


@pytest.mark.asyncio
async def test_overlay_cancellation_during_display_clears_then_preserves_cancelled_error() -> None:
    backend = _VisualizationBackend()
    events: list[tuple[str, dict[str, object]]] = []
    clock = _BlockingClock()
    task = asyncio.create_task(_execute(_tail(backend, events, clock=clock)))
    await clock.entered.wait()

    task.cancel()

    with pytest.raises(asyncio.CancelledError):
        await task
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.failed"
    assert events[-1][1]["error_code"] == "cancelled"
    assert events[-1][1]["cleanup_verified"] is True
    assert events[-1][1]["settlement_verified"] is True


@pytest.mark.asyncio
async def test_overlay_cancellation_during_clear_drains_receipt_without_replacing_cancellation() -> None:
    backend = _VisualizationBackend(block_clear=True)
    events: list[tuple[str, dict[str, object]]] = []
    task = asyncio.create_task(_execute(_tail(backend, events, clock=_Clock())))
    entered = await asyncio.to_thread(backend.clear_entered.wait, 1.0)
    assert entered is True

    task.cancel()
    backend.clear_release.set()

    with pytest.raises(asyncio.CancelledError):
        await task
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.failed"
    assert events[-1][1]["error_code"] == "cancelled"
    assert events[-1][1]["cleanup_verified"] is True
    assert events[-1][1]["overlay_clear_cleared_count"] == 1


@pytest.mark.asyncio
async def test_overlay_clear_receipt_failure_is_explicitly_settlement_unknown() -> None:
    backend = _VisualizationBackend(clear_result=replace(_VisualizationBackend().clear_result, cleared_count=0))
    events: list[tuple[str, dict[str, object]]] = []

    with pytest.raises(VisualizationOverlayExecutionError) as caught:
        await _execute(_tail(backend, events, clock=_Clock()))

    assert caught.value.code is VisualizationOverlayErrorCode.CLEANUP_FAILURE
    assert len(backend.cleared) == 1
    assert events[-1][0] == "mission.liquid.settlement_unknown"
    assert events[-1][1]["cleanup_attempted"] is True
    assert events[-1][1]["cleanup_verified"] is False
    assert events[-1][1]["settlement_verified"] is False


def test_overlay_requires_both_public_visualization_ports() -> None:
    with pytest.raises(TypeError, match="clear"):
        MissionVisualizationOverlayTail(
            SimpleNamespace(publish=lambda *args, **kwargs: None),
            lambda topic, payload: (topic, payload),
        )


@pytest.mark.parametrize("motion_name", ["", " "])
def test_overlay_admission_requires_a_non_empty_motion_name(motion_name: str) -> None:
    with pytest.raises(ValueError, match="motion_name must be a non-empty string"):
        _admission(motion_name=motion_name)


@pytest.mark.asyncio
@pytest.mark.parametrize("motion_ordinal", [0, True])
async def test_overlay_execution_requires_a_positive_integer_motion_ordinal(
    motion_ordinal: int,
) -> None:
    backend = _VisualizationBackend()
    events: list[tuple[str, dict[str, object]]] = []

    with pytest.raises(ValueError, match="motion_ordinal must be a positive integer"):
        await _tail(backend, events, clock=_Clock()).execute(
            _admission(),
            motion_ordinal=motion_ordinal,
            acquire_authorization=_acquire(),
        )

    assert backend.published == []
    assert backend.cleared == []
    assert events == []
