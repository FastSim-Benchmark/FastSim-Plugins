"""Mission-owned execution and evidence adapter for one FluidMotion."""

from __future__ import annotations

import asyncio
import math
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass

from fastsim.api.frames import FrameKind
from fastsim.api.planning import PlanningCaptureView
from fastsim.runtime import FluidEmitterState, FluidEmitterStatus

from .task.effects import (
    ConfiguredFluidEffect,
    FluidEffectCleanupOutcome,
    FluidEffectErrorCode,
    FluidEffectExecutionError,
    FluidEffectPlan,
    FluidEffectReceipt,
    FluidEffectRunner,
    FluidEmitterPort,
    FluidFillEffect,
    FluidSourceKind,
    VisualFillEffect,
    compile_visual_fill_effect,
)


@dataclass(frozen=True, slots=True)
class MissionFluidCaptureEvidence:
    """Fresh public planning-capture proof for the declared fluid source."""

    capture_id: str
    run_id: str
    generation: int
    sim_tick: int
    source_entity_id: str | None
    source_link_name: str | None
    source_frame_id: str

    def __post_init__(self) -> None:
        for name in (
            "capture_id",
            "run_id",
            "source_frame_id",
        ):
            if type(getattr(self, name)) is not str or not getattr(self, name):
                raise ValueError(f"{name} must be a non-empty string")
        for name in ("source_entity_id", "source_link_name"):
            value = getattr(self, name)
            if value is not None and (type(value) is not str or not value):
                raise ValueError(f"{name} must be a non-empty string or None")
        for name in ("generation", "sim_tick"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative integer")


@dataclass(frozen=True, slots=True)
class MissionFluidAuthorization:
    """A validated planning capture whose lease remains open through activation."""

    evidence: MissionFluidCaptureEvidence
    close: Callable[[], Awaitable[None]]

    def __post_init__(self) -> None:
        if type(self.evidence) is not MissionFluidCaptureEvidence:
            raise TypeError("evidence must be exact MissionFluidCaptureEvidence")
        if not callable(self.close):
            raise TypeError("close must be callable")


class MissionFluidTail:
    """Run one deterministic visual-only FluidMotion and publish bounded evidence."""

    def __init__(
        self,
        service: FluidEmitterPort,
        publish: Callable[[str, Mapping[str, object]], object],
        *,
        runner: FluidEffectRunner | None = None,
    ) -> None:
        for operation in ("start", "status", "stop", "set_enabled"):
            if not callable(getattr(service, operation, None)):
                raise TypeError(f"fluid emitter service requires a callable {operation} port")
        if not callable(publish):
            raise TypeError("publish must be callable")
        self._publish = publish
        self._runner = FluidEffectRunner(service) if runner is None else runner

    async def execute(
        self,
        effect: FluidFillEffect,
        *,
        action_name: str,
        action_ordinal: int,
        motion_name: str,
        motion_ordinal: int,
        operation_scope: str | None = None,
        entity_aliases: Mapping[str, str] | None = None,
        configured_plan: FluidEffectPlan | None = None,
        acquire_authorization: Callable[[], Awaitable[MissionFluidAuthorization]],
        timeout_s: float,
    ) -> FluidEffectReceipt:
        """Reserve paused, capture fresh source identity, activate, and settle."""

        if type(action_name) is not str or not action_name:
            raise ValueError("action_name must be a non-empty string")
        if type(action_ordinal) is not int or action_ordinal < 1:
            raise ValueError("action_ordinal must be a positive integer")
        if type(motion_name) is not str or not motion_name:
            raise ValueError("motion_name must be a non-empty string")
        if type(motion_ordinal) is not int or motion_ordinal < 1:
            raise ValueError("motion_ordinal must be a positive integer")
        if not callable(acquire_authorization):
            raise TypeError("acquire_authorization must be callable")
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)):
            raise TypeError("timeout_s must be a finite positive number")
        timeout = float(timeout_s)
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("timeout_s must be a finite positive number")

        if type(effect) is ConfiguredFluidEffect:
            if type(configured_plan) is not FluidEffectPlan or not configured_plan.configured:
                raise TypeError("configured fluid effect requires its exact prepared configured plan")
            plan = configured_plan
            if plan.request.fluid_id != effect.fluid_id or plan.emitter_id != effect.emitter_id:
                raise ValueError("configured fluid effect differs from its prepared plan")
        elif type(effect) is VisualFillEffect:
            if configured_plan is not None or operation_scope is None or entity_aliases is None:
                raise TypeError("dynamic fluid effect requires operation_scope and entity_aliases only")
            plan = compile_visual_fill_effect(
                effect,
                operation_scope=operation_scope,
                entity_aliases=entity_aliases,
            )
        else:
            raise TypeError("effect must be an exact configured or dynamic fluid effect")
        request = plan.request
        attachment = plan.request.attachment
        source_entity_id = None if attachment is None else attachment.parent
        common = self._common_payload(
            effect,
            plan=plan,
            action_name=action_name,
            action_ordinal=action_ordinal,
            motion_name=motion_name,
            motion_ordinal=motion_ordinal,
            operation_id=plan.operation_id,
            digest_sha256=plan.digest_sha256,
            source_entity_id=source_entity_id,
            capture=None,
        )
        cleanup: FluidEffectCleanupOutcome | None = None

        async def authorize(
            prepared: FluidEmitterStatus,
            activate: Callable[[int], FluidEmitterStatus],
        ) -> FluidEmitterStatus:
            nonlocal common
            authorization = await acquire_authorization()
            if type(authorization) is not MissionFluidAuthorization:
                raise TypeError("acquire_authorization must return exact MissionFluidAuthorization")
            capture = authorization.evidence
            try:
                self._validate_capture(
                    plan,
                    source_entity_id=source_entity_id,
                    capture=capture,
                )
                if capture.generation != prepared.generation:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.GENERATION_CHANGED,
                        plan.operation_id,
                        "fluid emitter generation differs from its fresh planning capture",
                    )
                if capture.sim_tick < prepared.started_tick:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.IDENTITY_MISMATCH,
                        plan.operation_id,
                        "fluid capture predates the paused emitter reservation",
                    )
                common = self._common_payload(
                    effect,
                    plan=plan,
                    action_name=action_name,
                    action_ordinal=action_ordinal,
                    motion_name=motion_name,
                    motion_ordinal=motion_ordinal,
                    operation_id=plan.operation_id,
                    digest_sha256=plan.digest_sha256,
                    source_entity_id=source_entity_id,
                    capture=capture,
                )
                self._publish(
                    "mission.liquid.requested",
                    {
                        **common,
                        "rate_ml_s": request.flow_rate_ml_s,
                        "volume_ml": request.volume_ml,
                        "duration_s": request.duration_s,
                        "particle_count": request.particle_count,
                        "seed": request.seed,
                        "emitter_state": prepared.state.value,
                        "emitter_generation": prepared.generation,
                        "started_tick": prepared.started_tick,
                        "reserved_particles": prepared.reserved_particles,
                        "emitted_particles": prepared.emitted_particles,
                        "emitted_volume_ml": prepared.emitted_volume_ml,
                        "flowing": prepared.flowing,
                        "terminal_status": "running",
                    },
                )
                if prepared.state is FluidEmitterState.PAUSED:
                    authorized = activate(capture.generation)
                elif prepared.state is FluidEmitterState.COMPLETED:
                    authorized = prepared
                else:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        f"fresh capture cannot authorize emitter state {prepared.state.value!r}",
                    )
            except BaseException as error:
                try:
                    await authorization.close()
                except BaseException as close_error:
                    error.add_note(
                        f"fluid planning-capture lease close also failed: {type(close_error).__name__}: {close_error}"
                    )
                raise
            await authorization.close()
            return authorized

        def on_started(status: FluidEmitterStatus) -> None:
            self._publish(
                "mission.liquid.started",
                {
                    **common,
                    "emitter_state": status.state.value,
                    "emitter_generation": status.generation,
                    "started_tick": status.started_tick,
                    "reserved_particles": status.reserved_particles,
                    "emitted_particles": status.emitted_particles,
                    "emitted_volume_ml": status.emitted_volume_ml,
                    "flowing": status.flowing,
                    "terminal_status": "running",
                },
            )

        def on_cleanup(outcome: FluidEffectCleanupOutcome) -> None:
            nonlocal cleanup
            cleanup = outcome

        try:
            receipt = await self._runner.execute(
                plan,
                timeout_s=timeout,
                authorize=authorize,
                on_started=on_started,
                on_cleanup=on_cleanup,
            )
        except BaseException as error:
            code = (
                "cancelled"
                if isinstance(error, asyncio.CancelledError)
                else error.code.value
                if isinstance(error, FluidEffectExecutionError)
                else "unexpected_failure"
            )
            topic = (
                "mission.liquid.failed"
                if cleanup is not None and cleanup.verified
                else "mission.liquid.settlement_unknown"
            )
            self._publish_failure_safely(
                topic,
                common,
                error,
                error_code=code,
                cleanup=cleanup,
            )
            raise

        try:
            self._publish(
                "mission.liquid.settled",
                {
                    **common,
                    "emitter_generation": receipt.generation,
                    "started_tick": receipt.started_tick,
                    "reserved_particles": receipt.emitted_particles,
                    "emitted_particles": receipt.emitted_particles,
                    "emitted_volume_ml": receipt.emitted_volume_ml,
                    "flowing": False,
                    "stop_reason": receipt.stop_reason,
                    "result": "visual_dispense_completed",
                    "terminal_status": "succeeded",
                },
            )
        except BaseException as error:
            error.add_note("the visual emitter settled, but mission.liquid.settled publication failed")
            self._publish_failure_safely(
                "mission.liquid.failed",
                common,
                error,
                error_code="event_publish_failure",
                cleanup=None,
                receipt=receipt,
            )
            raise
        return receipt

    @staticmethod
    def _validate_capture(
        plan: FluidEffectPlan,
        *,
        source_entity_id: str | None,
        capture: MissionFluidCaptureEvidence,
    ) -> None:
        if capture.source_entity_id != source_entity_id:
            raise ValueError("fluid capture source entity differs from the compiled effect source")
        attachment = plan.request.attachment
        expected_link = None if attachment is None else attachment.link_name
        if capture.source_link_name != expected_link:
            raise ValueError("fluid capture source link differs from the compiled effect source")
        if attachment is None and (capture.source_entity_id is not None or capture.source_link_name is not None):
            raise ValueError("world fluid source cannot carry captured entity or link evidence")

    @staticmethod
    def _common_payload(
        effect: FluidFillEffect,
        *,
        plan: FluidEffectPlan,
        action_name: str,
        action_ordinal: int,
        motion_name: str,
        motion_ordinal: int,
        operation_id: str,
        digest_sha256: str,
        source_entity_id: str | None,
        capture: MissionFluidCaptureEvidence | None,
    ) -> dict[str, object]:
        attachment = plan.request.attachment
        source_kind = (
            FluidSourceKind.WORLD
            if attachment is None
            else FluidSourceKind.LINK
            if attachment.link_name is not None
            else FluidSourceKind.ENTITY
        )
        return {
            "action": action_name,
            "action_ordinal": action_ordinal,
            "motion": motion_name,
            "ordinal": motion_ordinal,
            "operation_id": operation_id,
            "emitter_id": plan.emitter_id,
            "request_sha256": digest_sha256,
            "verification": effect.verification.value,
            "renderer": "particle_emitter",
            "evidence_mode": "particle_emitter",
            "claims_particle_state": True,
            "claims_reservoir_state": False,
            "claims_received_volume": False,
            "source_kind": source_kind.value,
            "source_entity_id": source_entity_id,
            "source_link_name": None if attachment is None else attachment.link_name,
            "source_frame_id": None if capture is None else capture.source_frame_id,
            "fluid_id": plan.request.fluid_id,
            "capture_id": None if capture is None else capture.capture_id,
            "capture_run_id": None if capture is None else capture.run_id,
            "capture_generation": None if capture is None else capture.generation,
            "capture_sim_tick": None if capture is None else capture.sim_tick,
        }

    def _publish_failure_safely(
        self,
        topic: str,
        common: Mapping[str, object],
        error: BaseException,
        *,
        error_code: str,
        cleanup: FluidEffectCleanupOutcome | None,
        receipt: FluidEffectReceipt | None = None,
    ) -> None:
        try:
            self._publish_failure(
                topic,
                common,
                error,
                error_code=error_code,
                cleanup=cleanup,
                receipt=receipt,
            )
        except BaseException as publish_error:
            error.add_note(f"{topic} publication also failed: {type(publish_error).__name__}: {publish_error}")

    def _publish_failure(
        self,
        topic: str,
        common: Mapping[str, object],
        error: BaseException,
        *,
        error_code: str,
        cleanup: FluidEffectCleanupOutcome | None,
        receipt: FluidEffectReceipt | None,
    ) -> None:
        status = None if cleanup is None else cleanup.status
        settlement_verified = (cleanup is not None and cleanup.verified) or receipt is not None
        self._publish(
            topic,
            {
                **common,
                "error_code": error_code,
                "error_type": type(error).__name__,
                "message": (str(error) or type(error).__name__).replace("\x00", "\\0")[:1024],
                "cleanup_attempted": False if cleanup is None else cleanup.attempted,
                "cleanup_verified": False if cleanup is None else cleanup.verified,
                "cleanup_error_type": None if cleanup is None else cleanup.error_type,
                "cleanup_message": None if cleanup is None else cleanup.message,
                "settlement_verified": settlement_verified,
                "emitter_state": (
                    status.state.value
                    if status is not None
                    else FluidEmitterState.COMPLETED.value
                    if receipt is not None
                    else None
                ),
                "emitter_generation": (
                    status.generation if status is not None else receipt.generation if receipt is not None else None
                ),
                "started_tick": (
                    status.started_tick if status is not None else receipt.started_tick if receipt is not None else None
                ),
                "reserved_particles": (
                    status.reserved_particles
                    if status is not None
                    else receipt.emitted_particles
                    if receipt is not None
                    else None
                ),
                "emitted_particles": (
                    status.emitted_particles
                    if status is not None
                    else receipt.emitted_particles
                    if receipt is not None
                    else None
                ),
                "emitted_volume_ml": (
                    status.emitted_volume_ml
                    if status is not None
                    else receipt.emitted_volume_ml
                    if receipt is not None
                    else None
                ),
                "flowing": status.flowing if status is not None else False if receipt is not None else None,
                "stop_reason": (
                    status.stop_reason if status is not None else receipt.stop_reason if receipt is not None else None
                ),
                "terminal_status": "unknown" if topic.endswith("settlement_unknown") else "failed",
            },
        )


def capture_fluid_source_evidence(
    view: PlanningCaptureView,
    *,
    expected_run_id: str,
    source_entity_id: str | None,
    source_link_name: str | None,
) -> MissionFluidCaptureEvidence:
    """Validate fresh public identity and frame evidence for a fluid source."""

    if type(expected_run_id) is not str or not expected_run_id:
        raise ValueError("expected_run_id must be a non-empty string")
    if source_entity_id is not None and (type(source_entity_id) is not str or not source_entity_id):
        raise ValueError("source_entity_id must be a non-empty string or None")
    if source_link_name is not None and (type(source_link_name) is not str or not source_link_name):
        raise ValueError("source_link_name must be a non-empty string or None")
    if source_link_name is not None and source_entity_id is None:
        raise ValueError("source_link_name requires source_entity_id")

    scene = view.scene_state
    catalog = view.scene_catalog
    if (view.run_id, scene.run_id, catalog.run_id) != (expected_run_id,) * 3:
        raise ValueError("fluid capture run identity is inconsistent")
    if (view.generation, scene.generation, catalog.generation) != (view.generation,) * 3:
        raise ValueError("fluid capture generation is inconsistent")
    if view.publication.sim_tick != scene.sim_tick:
        raise ValueError("fluid capture publication and scene tick differ")
    if scene.catalog_revision != catalog.catalog_revision:
        raise ValueError("fluid capture catalog revisions differ")

    if source_entity_id is not None:
        source_descriptors = tuple(item for item in catalog.entities if item.entity_id == source_entity_id)
        if len(source_descriptors) != 1:
            raise ValueError("fluid source is absent from the captured scene catalog")
        if source_link_name is not None:
            source_links = tuple(
                item
                for item in catalog.links
                if item.entity_id == source_entity_id and item.authored_name == source_link_name
            )
            if len(source_links) != 1:
                raise ValueError("fluid source link has no unique authored capture identity")

    frame_catalog = view.frame_catalog
    if frame_catalog.run_id != expected_run_id or frame_catalog.generation != view.generation:
        raise ValueError("fluid capture frame identity is inconsistent")
    if source_link_name is not None:
        source_link = source_links[0]
        source_frames = tuple(
            item
            for item in frame_catalog.frames
            if item.frame_id == source_link.frame_id
            and item.kind is FrameKind.LINK
            and item.owner_entity_id == source_entity_id
            and item.owner_link_id == source_link.link_id
        )
        if len(source_frames) != 1:
            raise ValueError("fluid source link frame has no unique captured frame identity")
        source_frame_id = source_frames[0].frame_id
    elif source_entity_id is not None:
        source_frames = tuple(
            item
            for item in frame_catalog.frames
            if item.owner_entity_id == source_entity_id and item.owner_link_id is None and item.kind is FrameKind.BASE
        )
        if len(source_frames) != 1:
            raise ValueError("fluid source entity has no unique captured base frame")
        source_frame_id = source_frames[0].frame_id
    else:
        world_frames = tuple(item for item in frame_catalog.frames if item.kind is FrameKind.WORLD)
        if len(world_frames) != 1:
            raise ValueError("fluid world source has no unique captured world frame")
        source_frame_id = world_frames[0].frame_id

    return MissionFluidCaptureEvidence(
        capture_id=view.capture_id,
        run_id=view.run_id,
        generation=view.generation,
        sim_tick=scene.sim_tick,
        source_entity_id=source_entity_id,
        source_link_name=source_link_name,
        source_frame_id=source_frame_id,
    )


__all__ = (
    "MissionFluidAuthorization",
    "MissionFluidCaptureEvidence",
    "MissionFluidTail",
    "capture_fluid_source_evidence",
)
