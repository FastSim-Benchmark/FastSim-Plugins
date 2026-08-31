"""Public-visualization renderer for a Mission visual fluid emission."""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Awaitable, Callable, Mapping, Sequence
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, TypeVar, cast

from fastsim.api.visualization import (
    VisualizationClearResult,
    VisualizationPrimitive,
    VisualizationPublishResult,
    points,
)

from ._fluid_tail import MissionFluidAuthorization, MissionFluidCaptureEvidence
from .task.effects import (
    AsyncioFluidEffectClock,
    FluidEffectClock,
    FluidEffectRenderer,
    FluidSourceKind,
    VisualFillEffect,
    VisualizationOverlayEffectPlan,
    compile_visualization_overlay_effect,
)

_OVERLAY_LAYER = "mission.liquid.overlay"
_OVERLAY_SAMPLE_COUNT = 16
_OVERLAY_MAX_LATERAL_RADIUS_M = 1.0
_MAX_TIMEOUT_S = 3_600.0
_T = TypeVar("_T")


class VisualizationOverlayPort(Protocol):
    """Public ``VisualizationService`` subset consumed by the overlay renderer."""

    def publish(
        self,
        primitives: Sequence[VisualizationPrimitive],
        *,
        event_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationPublishResult: ...

    def clear(
        self,
        *,
        layer: str | None = None,
        group: str | None = None,
        primitive_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationClearResult: ...


class VisualizationOverlayErrorCode(StrEnum):
    SERVICE_FAILURE = "service_failure"
    INVALID_RECEIPT = "invalid_receipt"
    IDENTITY_MISMATCH = "identity_mismatch"
    CLOCK_FAILURE = "clock_failure"
    TIMEOUT = "timeout"
    CLEANUP_FAILURE = "cleanup_failure"


class VisualizationOverlayExecutionError(RuntimeError):
    """One bounded overlay operation failed its public-service contract."""

    def __init__(self, code: VisualizationOverlayErrorCode, operation_id: str, message: str) -> None:
        self.code = code
        self.operation_id = operation_id
        self.message = message
        super().__init__(f"{operation_id}: {message}")


@dataclass(frozen=True, slots=True)
class VisualizationOverlayReceipt:
    """Strict publish/clear evidence, without any physical-fluid assertion."""

    operation_id: str
    digest_sha256: str
    capture: MissionFluidCaptureEvidence
    publish: VisualizationPublishResult
    clear: VisualizationClearResult
    display_duration_s: float
    visual_sample_count: int


@dataclass(frozen=True, slots=True)
class MissionVisualizationOverlayAdmission:
    """Immutable overlay plan admitted before Mission acquires runtime ports."""

    effect: VisualFillEffect
    plan: VisualizationOverlayEffectPlan
    action_name: str
    action_ordinal: int
    motion_name: str
    timeout_s: float

    def __post_init__(self) -> None:
        effect = self.effect
        plan = self.plan
        if type(effect) is not VisualFillEffect or effect.renderer is not FluidEffectRenderer.VISUALIZATION_OVERLAY:
            raise TypeError("overlay admission requires an exact visualization_overlay VisualFillEffect")
        if type(plan) is not VisualizationOverlayEffectPlan:
            raise TypeError("overlay admission requires an exact VisualizationOverlayEffectPlan")
        if type(self.action_name) is not str or not self.action_name:
            raise ValueError("action_name must be a non-empty string")
        if type(self.action_ordinal) is not int or self.action_ordinal < 1:
            raise ValueError("action_ordinal must be a positive integer")
        if type(self.motion_name) is not str or not self.motion_name.strip():
            raise ValueError("motion_name must be a non-empty string")
        timeout = _bounded_timeout(self.timeout_s)
        if (
            plan.fluid_label != effect.fluid_label
            or plan.display_duration_s != _overlay_display_duration(effect)
            or (plan.source_entity_id is None) != (effect.source.entity_alias is None)
        ):
            raise ValueError("overlay admission plan differs from its admitted effect")
        if plan.display_duration_s >= timeout:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.TIMEOUT,
                plan.operation_id,
                "overlay display duration must be shorter than timeout_s so cleanup remains bounded",
            )
        object.__setattr__(self, "timeout_s", timeout)


def admit_visualization_overlay_effect(
    effect: VisualFillEffect,
    *,
    action_name: str,
    action_ordinal: int,
    motion_name: str,
    operation_scope: str,
    entity_aliases: Mapping[str, str],
    timeout_s: float,
) -> MissionVisualizationOverlayAdmission:
    """Compile and budget-check one overlay before Mission runtime side effects."""

    plan = compile_visualization_overlay_effect(
        effect,
        operation_scope=operation_scope,
        entity_aliases=entity_aliases,
    )
    return MissionVisualizationOverlayAdmission(
        effect=effect,
        plan=plan,
        action_name=action_name,
        action_ordinal=action_ordinal,
        motion_name=motion_name,
        timeout_s=timeout_s,
    )


@dataclass(frozen=True, slots=True)
class _CleanupOutcome:
    attempted: bool
    verified: bool
    result: VisualizationClearResult | None = None
    error_type: str | None = None
    message: str | None = None


class MissionVisualizationOverlayTail:
    """Render, hold, and clear one deterministic developer-visualization stream."""

    def __init__(
        self,
        service: VisualizationOverlayPort,
        publish_event: Callable[[str, Mapping[str, object]], object],
        *,
        clock: FluidEffectClock | None = None,
    ) -> None:
        for operation in ("publish", "clear"):
            if not callable(getattr(service, operation, None)):
                raise TypeError(f"visualization overlay service requires a callable {operation} port")
        if not callable(publish_event):
            raise TypeError("publish_event must be callable")
        self._service = service
        self._publish_event = publish_event
        self._clock = AsyncioFluidEffectClock() if clock is None else clock

    async def execute(
        self,
        admission: MissionVisualizationOverlayAdmission,
        *,
        motion_ordinal: int,
        acquire_authorization: Callable[[], Awaitable[MissionFluidAuthorization]],
    ) -> VisualizationOverlayReceipt:
        if type(admission) is not MissionVisualizationOverlayAdmission:
            raise TypeError("overlay tail requires an exact MissionVisualizationOverlayAdmission")
        if type(motion_ordinal) is not int or motion_ordinal < 1:
            raise ValueError("motion_ordinal must be a positive integer")
        if not callable(acquire_authorization):
            raise TypeError("acquire_authorization must be callable")
        effect = admission.effect
        plan = admission.plan
        action_name = admission.action_name
        action_ordinal = admission.action_ordinal
        motion_name = admission.motion_name
        timeout = admission.timeout_s

        start = self._clock_now(plan.operation_id)
        deadline = start + timeout
        service_deadline = time.monotonic() + timeout
        authorization: MissionFluidAuthorization | None = None
        capture: MissionFluidCaptureEvidence | None = None
        common = self._common_payload(
            effect,
            plan,
            action_name=action_name,
            action_ordinal=action_ordinal,
            motion_name=motion_name,
            motion_ordinal=motion_ordinal,
            capture=None,
        )
        publish_attempted = False
        publish_verified = False
        publish_result: VisualizationPublishResult | None = None
        cleanup = _CleanupOutcome(False, False)
        primitive = None

        try:
            authorization = await acquire_authorization()
            if type(authorization) is not MissionFluidAuthorization:
                raise TypeError("acquire_authorization must return exact MissionFluidAuthorization")
            capture = authorization.evidence
            self._validate_capture(effect, plan, capture)
            common = self._common_payload(
                effect,
                plan,
                action_name=action_name,
                action_ordinal=action_ordinal,
                motion_name=motion_name,
                motion_ordinal=motion_ordinal,
                capture=capture,
            )
            primitive = _overlay_primitive(effect, plan, capture.source_frame_id)
            self._publish_event(
                "mission.liquid.requested",
                {
                    **common,
                    **_request_payload(effect, plan),
                    "visual_sample_count": _OVERLAY_SAMPLE_COUNT,
                    "terminal_status": "running",
                },
            )

            publish_attempted = True

            def retain_publish(value: object) -> None:
                nonlocal publish_result
                if type(value) is VisualizationPublishResult:
                    publish_result = value

            try:
                try:
                    raw_publish = await _retained_sync_call(
                        lambda: self._service.publish(
                            (primitive,),
                            event_id=plan.operation_id,
                            expected_generation=capture.generation,
                            deadline_s=self._remaining_service_budget(service_deadline, plan.operation_id),
                        ),
                        retain=retain_publish,
                    )
                except asyncio.CancelledError:
                    raise
                except VisualizationOverlayExecutionError:
                    raise
                except Exception as error:
                    raise VisualizationOverlayExecutionError(
                        VisualizationOverlayErrorCode.SERVICE_FAILURE,
                        plan.operation_id,
                        f"visualization publish failed: {_bounded_message(error)}",
                    ) from error
            finally:
                await self._close_authorization(authorization)
                authorization = None
            publish_result = self._validate_publish(plan, capture, raw_publish)
            publish_verified = True
            self._publish_event(
                "mission.liquid.started",
                {
                    **common,
                    **_request_payload(effect, plan),
                    **_publish_payload(publish_result),
                    "visual_sample_count": _OVERLAY_SAMPLE_COUNT,
                    "terminal_status": "running",
                },
            )
            await self._wait_display(plan, deadline)

            def retain_cleanup(outcome: _CleanupOutcome) -> None:
                nonlocal cleanup
                cleanup = outcome

            cleanup = await self._clear_overlay(
                plan,
                capture,
                publish_result=publish_result,
                require_published=True,
                service_deadline=service_deadline,
                retain=retain_cleanup,
            )
            if not cleanup.verified or cleanup.result is None:
                raise VisualizationOverlayExecutionError(
                    VisualizationOverlayErrorCode.CLEANUP_FAILURE,
                    plan.operation_id,
                    cleanup.message or "visualization overlay cleanup was not verified",
                )
            receipt = VisualizationOverlayReceipt(
                operation_id=plan.operation_id,
                digest_sha256=plan.digest_sha256,
                capture=capture,
                publish=publish_result,
                clear=cleanup.result,
                display_duration_s=plan.display_duration_s,
                visual_sample_count=_OVERLAY_SAMPLE_COUNT,
            )
            self._publish_event(
                "mission.liquid.settled",
                {
                    **common,
                    **_request_payload(effect, plan),
                    **_publish_payload(publish_result),
                    **_clear_payload(cleanup.result),
                    "visual_sample_count": _OVERLAY_SAMPLE_COUNT,
                    "result": "visualization_overlay_completed",
                    "terminal_status": "succeeded",
                },
            )
            return receipt
        except BaseException as error:
            if authorization is not None:
                try:
                    await self._close_authorization(authorization)
                except BaseException as close_error:
                    error.add_note(
                        f"overlay planning-capture lease close also failed: {type(close_error).__name__}: {close_error}"
                    )
            if capture is not None and publish_attempted and not cleanup.attempted:
                cleanup = await self._clear_after_failure(
                    plan,
                    capture,
                    publish_result,
                    require_published=publish_verified,
                    service_deadline=time.monotonic() + timeout,
                    original=error,
                )
            topic = (
                "mission.liquid.settlement_unknown"
                if publish_attempted and not cleanup.verified
                else "mission.liquid.failed"
            )
            self._publish_failure_safely(
                topic,
                common,
                error,
                publish_result=publish_result,
                cleanup=cleanup,
            )
            raise

    async def _wait_display(self, plan: VisualizationOverlayEffectPlan, deadline: float) -> None:
        target = self._clock_now(plan.operation_id) + plan.display_duration_s
        while True:
            now = self._clock_now(plan.operation_id)
            if now >= target:
                return
            remaining = deadline - now
            if remaining <= 0.0:
                raise VisualizationOverlayExecutionError(
                    VisualizationOverlayErrorCode.TIMEOUT,
                    plan.operation_id,
                    "visualization overlay exceeded its bounded timeout",
                )
            delay = min(target - now, remaining)
            try:
                await self._clock.wait(delay)
            except asyncio.CancelledError:
                raise
            except Exception as error:
                raise VisualizationOverlayExecutionError(
                    VisualizationOverlayErrorCode.CLOCK_FAILURE,
                    plan.operation_id,
                    f"overlay clock wait failed: {error}",
                ) from error
            observed = self._clock_now(plan.operation_id)
            if observed <= now:
                raise VisualizationOverlayExecutionError(
                    VisualizationOverlayErrorCode.CLOCK_FAILURE,
                    plan.operation_id,
                    "overlay monotonic clock did not advance after a positive wait",
                )

    async def _clear_overlay(
        self,
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
        *,
        publish_result: VisualizationPublishResult | None,
        require_published: bool,
        service_deadline: float,
        retain: Callable[[_CleanupOutcome], None] | None = None,
    ) -> _CleanupOutcome:
        primitive_id = _primitive_id(plan)
        group = _group_id(plan)
        retained_result: VisualizationClearResult | None = None

        def retain_clear(value: object) -> None:
            nonlocal retained_result
            if type(value) is VisualizationClearResult:
                retained_result = value

        try:
            raw = await _retained_sync_call(
                lambda: self._service.clear(
                    layer=_OVERLAY_LAYER,
                    group=group,
                    primitive_id=primitive_id,
                    expected_generation=capture.generation,
                    deadline_s=self._remaining_service_budget(service_deadline, plan.operation_id),
                ),
                retain=retain_clear,
            )
            result = self._validate_clear(
                plan,
                capture,
                raw,
                publish_result,
                require_published=require_published,
            )
        except asyncio.CancelledError as cancellation:
            outcome = self._retained_clear_outcome(
                plan,
                capture,
                retained_result,
                publish_result,
                require_published=require_published,
                cancellation=cancellation,
            )
            if retain is not None:
                retain(outcome)
            raise
        except BaseException as error:
            outcome = _CleanupOutcome(
                True,
                False,
                error_type=type(error).__name__,
                message=_bounded_message(error),
            )
        else:
            outcome = _CleanupOutcome(True, True, result=result)
        if retain is not None:
            retain(outcome)
        return outcome

    def _retained_clear_outcome(
        self,
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
        retained: VisualizationClearResult | None,
        publish_result: VisualizationPublishResult | None,
        *,
        require_published: bool,
        cancellation: asyncio.CancelledError,
    ) -> _CleanupOutcome:
        if retained is None:
            return _CleanupOutcome(
                True,
                False,
                error_type=type(cancellation).__name__,
                message=_bounded_message(cancellation),
            )
        try:
            result = self._validate_clear(
                plan,
                capture,
                retained,
                publish_result,
                require_published=require_published,
            )
        except BaseException as error:
            cancellation.add_note(f"retained visualization clear receipt was invalid: {type(error).__name__}: {error}")
            return _CleanupOutcome(
                True,
                False,
                error_type=type(error).__name__,
                message=_bounded_message(error),
            )
        return _CleanupOutcome(True, True, result=result)

    async def _clear_after_failure(
        self,
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
        publish_result: VisualizationPublishResult | None,
        *,
        require_published: bool,
        service_deadline: float,
        original: BaseException,
    ) -> _CleanupOutcome:
        trusted_publish = publish_result if require_published else None
        try:
            return await self._clear_overlay(
                plan,
                capture,
                publish_result=trusted_publish,
                require_published=require_published,
                service_deadline=service_deadline,
            )
        except BaseException as cleanup_error:  # defensive: _clear_overlay normally returns an outcome
            original.add_note(f"visualization overlay clear also failed: {cleanup_error}")
            return _CleanupOutcome(
                True,
                False,
                error_type=type(cleanup_error).__name__,
                message=_bounded_message(cleanup_error),
            )

    @staticmethod
    async def _close_authorization(authorization: MissionFluidAuthorization) -> None:
        await authorization.close()

    def _clock_now(self, operation_id: str) -> float:
        try:
            value = self._clock.monotonic()
        except Exception as error:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.CLOCK_FAILURE,
                operation_id,
                f"overlay monotonic clock failed: {error}",
            ) from error
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.CLOCK_FAILURE,
                operation_id,
                "overlay monotonic clock returned a non-finite number",
            )
        return float(value)

    def _remaining(self, deadline: float, operation_id: str) -> float:
        remaining = deadline - self._clock_now(operation_id)
        if remaining <= 0.0:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.TIMEOUT,
                operation_id,
                "visualization overlay exceeded its bounded timeout",
            )
        return remaining

    @staticmethod
    def _remaining_service_budget(deadline: float, operation_id: str) -> float:
        """Return the public facade's relative budget from a real monotonic deadline."""

        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.TIMEOUT,
                operation_id,
                "visualization service budget expired",
            )
        return remaining

    @staticmethod
    def _validate_capture(
        effect: VisualFillEffect,
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
    ) -> None:
        if capture.source_entity_id != plan.source_entity_id:
            raise ValueError("overlay capture source differs from the compiled effect source")
        if capture.source_link_name != effect.source.link_name:
            raise ValueError("overlay capture source link differs from the compiled effect source")
        if effect.source.kind is FluidSourceKind.WORLD and (
            capture.source_entity_id is not None or capture.source_link_name is not None
        ):
            raise ValueError("world overlay source cannot carry entity or link evidence")

    @staticmethod
    def _validate_publish(
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
        value: object,
    ) -> VisualizationPublishResult:
        if type(value) is not VisualizationPublishResult:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.INVALID_RECEIPT,
                plan.operation_id,
                "visualization publish returned a non-canonical receipt",
            )
        result = value
        if result.run_id != capture.run_id or result.generation != capture.generation:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.IDENTITY_MISMATCH,
                plan.operation_id,
                "visualization publish run or generation differs from capture",
            )
        if result.sim_tick < capture.sim_tick:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.IDENTITY_MISMATCH,
                plan.operation_id,
                "visualization publish predates its capture",
            )
        if (
            result.accepted_count != 1
            or result.dropped_count != 0
            or result.filtered_count != 0
            or result.active_count < 1
            or result.budget_exceeded
            or result.sink_failures
        ):
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.INVALID_RECEIPT,
                plan.operation_id,
                "visualization publish was not accepted completely and without sink loss",
            )
        return result

    @staticmethod
    def _validate_clear(
        plan: VisualizationOverlayEffectPlan,
        capture: MissionFluidCaptureEvidence,
        value: object,
        publish_result: VisualizationPublishResult | None,
        *,
        require_published: bool,
    ) -> VisualizationClearResult:
        if type(value) is not VisualizationClearResult:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.INVALID_RECEIPT,
                plan.operation_id,
                "visualization clear returned a non-canonical receipt",
            )
        result = value
        minimum_tick = capture.sim_tick if publish_result is None else publish_result.sim_tick
        if result.run_id != capture.run_id or result.generation != capture.generation or result.sim_tick < minimum_tick:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.IDENTITY_MISMATCH,
                plan.operation_id,
                "visualization clear identity differs from capture/publish",
            )
        if require_published and result.cleared_count != 1:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.INVALID_RECEIPT,
                plan.operation_id,
                "visualization clear did not remove exactly the published overlay",
            )
        if not require_published and result.cleared_count not in {0, 1}:
            raise VisualizationOverlayExecutionError(
                VisualizationOverlayErrorCode.INVALID_RECEIPT,
                plan.operation_id,
                "visualization recovery clear removed an impossible number of exact-key overlays",
            )
        return result

    @staticmethod
    def _common_payload(
        effect: VisualFillEffect,
        plan: VisualizationOverlayEffectPlan,
        *,
        action_name: str,
        action_ordinal: int,
        motion_name: str,
        motion_ordinal: int,
        capture: MissionFluidCaptureEvidence | None,
    ) -> dict[str, object]:
        return {
            "action": action_name,
            "action_ordinal": action_ordinal,
            "motion": motion_name,
            "ordinal": motion_ordinal,
            "renderer": FluidEffectRenderer.VISUALIZATION_OVERLAY.value,
            "evidence_mode": "visualization_overlay",
            "operation_id": plan.operation_id,
            "request_sha256": plan.digest_sha256,
            "verification": effect.verification.value,
            "fluid_label": plan.fluid_label,
            "source_kind": effect.source.kind.value,
            "source_entity_id": plan.source_entity_id,
            "source_link_name": effect.source.link_name,
            "source_frame_id": None if capture is None else capture.source_frame_id,
            "capture_id": None if capture is None else capture.capture_id,
            "capture_run_id": None if capture is None else capture.run_id,
            "capture_generation": None if capture is None else capture.generation,
            "capture_sim_tick": None if capture is None else capture.sim_tick,
            "claims_particle_state": False,
            "claims_reservoir_state": False,
            "claims_received_volume": False,
        }

    def _publish_failure_safely(
        self,
        topic: str,
        common: Mapping[str, object],
        error: BaseException,
        *,
        publish_result: VisualizationPublishResult | None,
        cleanup: _CleanupOutcome,
    ) -> None:
        try:
            payload = {
                **common,
                **({} if publish_result is None else _publish_payload(publish_result)),
                **({} if cleanup.result is None else _clear_payload(cleanup.result)),
                "error_code": (
                    "cancelled"
                    if isinstance(error, asyncio.CancelledError)
                    else error.code.value
                    if isinstance(error, VisualizationOverlayExecutionError)
                    else "unexpected_failure"
                ),
                "error_type": type(error).__name__,
                "message": _bounded_message(error),
                "cleanup_attempted": cleanup.attempted,
                "cleanup_verified": cleanup.verified,
                "cleanup_error_type": cleanup.error_type,
                "cleanup_message": cleanup.message,
                "settlement_verified": cleanup.verified,
                "terminal_status": "unknown" if topic.endswith("settlement_unknown") else "failed",
            }
            self._publish_event(topic, payload)
        except BaseException as publish_error:
            error.add_note(f"{topic} publication also failed: {type(publish_error).__name__}: {publish_error}")


async def _retained_sync_call(
    function: Callable[[], _T],
    *,
    retain: Callable[[object], None] | None = None,
) -> _T:
    """Drain a bounded synchronous service call before cancellation escapes."""

    task = asyncio.create_task(asyncio.to_thread(function))
    try:
        result = await asyncio.shield(task)
    except asyncio.CancelledError as cancellation:
        repeated: asyncio.CancelledError | None = None
        while not task.done():
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError as error:
                if repeated is None:
                    repeated = error
            except BaseException:
                break
        if task.done() and not task.cancelled():
            try:
                retained = task.result()
            except BaseException as error:
                cancellation.add_note(
                    f"retained visualization service call also failed: {type(error).__name__}: {error}"
                )
            else:
                if retain is not None:
                    retain(retained)
        if repeated is not None:
            cancellation.add_note("additional cancellation while settling visualization service call")
        raise cancellation
    if retain is not None:
        retain(result)
    return result


def _overlay_primitive(
    effect: VisualFillEffect,
    plan: VisualizationOverlayEffectPlan,
    frame_id: str,
) -> VisualizationPrimitive:
    direction = _rotate(effect.source.orientation_xyzw, effect.source.direction)
    basis_u, basis_v = _orthogonal_basis(direction)
    extent = min(1.0, max(0.08, effect.speed_m_s * min(plan.display_duration_s, 0.5)))
    phase = (effect.seed % 360) * math.pi / 180.0
    positions: list[tuple[float, float, float]] = []
    for index in range(_OVERLAY_SAMPLE_COUNT):
        fraction = index / (_OVERLAY_SAMPLE_COUNT - 1)
        axial_distance = extent * fraction
        radius = min(
            _OVERLAY_MAX_LATERAL_RADIUS_M,
            effect.spread_radius_m * fraction + math.tan(math.radians(effect.spray_half_angle_deg)) * axial_distance,
        )
        angle = phase + index * 2.399963229728653
        positions.append(
            cast(
                tuple[float, float, float],
                tuple(
                    effect.source.position_m[axis]
                    + direction[axis] * axial_distance
                    + radius * (basis_u[axis] * math.cos(angle) + basis_v[axis] * math.sin(angle))
                    for axis in range(3)
                ),
            )
        )
    return points(
        _primitive_id(plan),
        positions,
        layer=_OVERLAY_LAYER,
        group=_group_id(plan),
        frame_id=frame_id,
        color_rgba=(0.12, 0.48, 0.92, 0.86),
        size=6.0,
        source="mission",
        metadata={
            "renderer": FluidEffectRenderer.VISUALIZATION_OVERLAY.value,
            "evidence_mode": "visualization_overlay",
            "operation_id": plan.operation_id,
            "request_sha256": plan.digest_sha256,
            "fluid_label": plan.fluid_label,
            "visual_sample_count": _OVERLAY_SAMPLE_COUNT,
            "claims_particle_state": False,
            "claims_received_volume": False,
        },
    )


def _request_payload(effect: VisualFillEffect, plan: VisualizationOverlayEffectPlan) -> dict[str, object]:
    return {
        "requested_rate_ml_s": effect.rate_ml_s,
        "requested_volume_ml": effect.completion.volume_ml,
        "requested_duration_s": effect.completion.duration_s,
        "display_duration_s": plan.display_duration_s,
        "seed": effect.seed,
    }


def _overlay_display_duration(effect: VisualFillEffect) -> float:
    duration_s = effect.completion.duration_s
    if duration_s is not None:
        return duration_s
    volume_ml = effect.completion.volume_ml
    if volume_ml is None:  # guarded by VisualFillEffect and the overlay compiler
        raise ValueError("visualization_overlay does not admit particle_count")
    return volume_ml / effect.rate_ml_s


def _publish_payload(result: VisualizationPublishResult) -> dict[str, object]:
    return {
        "overlay_publish_run_id": result.run_id,
        "overlay_publish_generation": result.generation,
        "overlay_publish_sim_tick": result.sim_tick,
        "overlay_publish_accepted_count": result.accepted_count,
        "overlay_publish_dropped_count": result.dropped_count,
        "overlay_publish_active_count": result.active_count,
        "overlay_publish_filtered_count": result.filtered_count,
        "overlay_publish_budget_exceeded": result.budget_exceeded,
        "overlay_publish_sink_failures": result.sink_failures,
    }


def _clear_payload(result: VisualizationClearResult) -> dict[str, object]:
    return {
        "overlay_clear_run_id": result.run_id,
        "overlay_clear_generation": result.generation,
        "overlay_clear_sim_tick": result.sim_tick,
        "overlay_clear_cleared_count": result.cleared_count,
    }


def _primitive_id(plan: VisualizationOverlayEffectPlan) -> str:
    return f"water_{plan.digest_sha256[:16]}"


def _group_id(plan: VisualizationOverlayEffectPlan) -> str:
    return f"fill_{plan.digest_sha256[:16]}"


def _orthogonal_basis(
    direction: tuple[float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    reference = (1.0, 0.0, 0.0) if abs(direction[0]) < 0.8 else (0.0, 1.0, 0.0)
    first = _normalize(_cross(direction, reference))
    return first, _normalize(_cross(direction, first))


def _cross(left: tuple[float, float, float], right: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def _normalize(value: tuple[float, float, float]) -> tuple[float, float, float]:
    norm = math.sqrt(sum(item * item for item in value))
    if norm <= 1.0e-12:
        raise ValueError("visualization overlay direction basis is degenerate")
    return tuple(item / norm for item in value)  # type: ignore[return-value]


def _rotate(
    quaternion_xyzw: tuple[float, float, float, float],
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    x, y, z, w = quaternion_xyzw
    q_vector = (x, y, z)
    uv = _cross(q_vector, vector)
    uuv = _cross(q_vector, uv)
    return tuple(vector[index] + 2.0 * (w * uv[index] + uuv[index]) for index in range(3))  # type: ignore[return-value]


def _bounded_timeout(value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError("timeout_s must be a finite positive number")
    result = float(value)
    if not math.isfinite(result) or not 0.0 < result <= _MAX_TIMEOUT_S:
        raise ValueError(f"timeout_s must be > 0 and <= {_MAX_TIMEOUT_S:g}")
    return result


def _bounded_message(error: BaseException) -> str:
    return (str(error) or type(error).__name__).replace("\x00", "\\0")[:1024]


__all__ = (
    "MissionVisualizationOverlayAdmission",
    "MissionVisualizationOverlayTail",
    "VisualizationOverlayErrorCode",
    "VisualizationOverlayExecutionError",
    "VisualizationOverlayPort",
    "VisualizationOverlayReceipt",
    "admit_visualization_overlay_effect",
)
