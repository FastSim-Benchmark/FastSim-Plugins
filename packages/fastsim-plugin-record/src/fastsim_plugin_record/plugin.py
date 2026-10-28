"""Managed lifecycle for the official FastSim Record data consumer."""

from __future__ import annotations

import asyncio
import dataclasses
import inspect
import logging
import time
from collections.abc import Mapping
from contextlib import suppress
from enum import Enum
from types import MappingProxyType
from typing import Any, cast

from fastsim.api.recording import RunCompletionRequest
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim.runtime import SubscriptionOverflowPolicy

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .channels import (
    ObservationCapturePlan,
    ObservationChannelConfigurationError,
    build_observation_capture_plan,
)
from .config import RecordConfig, RecordConfigurationError
from .diagnostics import exception_mapping, portable_diagnostic
from .geometry import capture_geometry_assets
from .appearance import capture_appearance_assets
from .lanes import BoundedLane
from .lifecycle import FinalizerRegistrationRequest, FinalizerResult
from .model import LaneName, StreamSpec, WorkerFailure
from .pumps import (
    SOURCE_CONTROL,
    SOURCE_EVENTS,
    SOURCE_FLUID,
    SOURCE_LIFECYCLE,
    SOURCE_MEDIA,
    SOURCE_OBSERVATIONS,
    SOURCE_RENDER_STATE,
    CapturePump,
    ControlTranslator,
    EventTranslator,
    FailureLatch,
    FluidTranslator,
    MediaTranslator,
    ObservationChannelTranslator,
    ObservationTranslator,
    RenderStateTranslator,
    ReplayProvenanceTracker,
    TerminalCutTracker,
    translate_lifecycle,
)
from .streams import (
    control_streams,
    fluid_emission_stream,
    lifecycle_stream,
    plugin_event_stream,
    render_state_cadence_stream,
    render_state_stream,
)
from .worker import RecordWorker, WriterSummary

_SERVICE_IDS = {
    "control.audit": "fastsim.control.audit@1",
    "event.subscribe": "fastsim.event.subscribe@1",
    "fluid.audit": "fastsim.fluid.audit@1",
    "run.lifecycle": "fastsim.run.lifecycle@1",
    "run.manifest": "fastsim.run.manifest@1",
    "run.output": "fastsim.run.output@1",
    "observations": "fastsim.observations@1",
    "media": "fastsim.media@1",
    "render.state.capture": "fastsim.render-state.capture@1",
    "scene.geometry": "fastsim.scene.geometry@2",
}


class RecordPlugin:
    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Record plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "data_consumer",
        ):
            raise PluginContractError("Record plugin binding does not match its component contract")
        self._binding = binding
        self._config: RecordConfig | None = None
        self._lanes: dict[LaneName, BoundedLane] = {}
        self._stream_lanes: dict[str, BoundedLane] = {}
        self._worker: RecordWorker | None = None
        self._observation_translator: ObservationChannelTranslator | None = None
        self._replay_provenance: ReplayProvenanceTracker | None = None
        self._pumps: list[CapturePump] = []
        self._subscriptions: list[Any] = []
        self._failures = FailureLatch()
        self._tracker = TerminalCutTracker()
        self._transaction: Any | None = None
        self._write_lease: Any | None = None
        self._finalizer: Any | None = None
        self._lifecycle: Any | None = None
        self._failure_monitor: asyncio.Task[None] | None = None
        self._failure_completion_requested = False
        self._failure_completion_request: Mapping[str, object] | None = None
        self._failure_completion_receipt: object | None = None
        self._failure_completion_error: Mapping[str, str] | None = None
        self._lifecycle_completion_snapshot: Mapping[str, object] | None = None
        self._commit_receipt: object | None = None
        self._prepared = False
        self._started = False
        self._stopped = False
        self._closed = False
        self._stop_stage = "not_started"
        self._stop_lock = asyncio.Lock()

    @property
    def worker_failure(self) -> WorkerFailure | None:
        worker = self._worker
        return None if worker is None else worker.failure

    @property
    def diagnostics(self) -> Mapping[str, object]:
        """Return a bounded cold-path snapshot; no tick callback calls this property."""

        return MappingProxyType(self._diagnostics_snapshot())

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._prepared:
            raise PluginContractError("Record plugin was already prepared")
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Record runtime context differs from the factory binding")
        try:
            config = RecordConfig.from_mapping(self._binding.config)
            self._validate_phase_02b_shape(config)
            control = self._require_service(context, "control.audit")
            events = self._require_service(context, "event.subscribe")
            lifecycle = self._require_service(context, "run.lifecycle")
            manifest_service = self._require_service(context, "run.manifest")
            output = self._require_service(context, "run.output")
            fluid = self._require_service(context, "fluid.audit") if "fluid.audit" in context.services else None
            geometry_service = (
                self._require_service(context, "scene.geometry") if config.streams.geometry.enabled else None
            )
            geometry_bundle = await capture_geometry_assets(geometry_service) if geometry_service is not None else None
            render_state = (
                self._require_service(context, "render.state.capture")
                if config.streams.render_state.enabled or config.streams.geometry.enabled
                else None
            )
            media = self._require_service(context, "media") if "media" in context.services else None
            media_descriptors = () if media is None else tuple(media.descriptors)
            encoded_media_channels = frozenset(
                str(descriptor.source_channel) for descriptor in media_descriptors
            )
            manifest_value = manifest_service.get()
            manifest = _manifest_mapping(manifest_value)
            if config.replay_source_data:
                # The finalized source merge preserves the source appearance and texture
                # assets. Capturing the target's pre-Replay defaults would be incorrect.
                appearance_assets, appearance_status = (), {"status": "source_recording"}
            else:
                appearance_assets, appearance_status = await capture_appearance_assets(render_state, config.appearance)
            manifest = {**manifest, "appearance_capture": appearance_status}
            if config.replay_source_data and not any(
                item.get("identity") == "plugin://fastsim/replay" for item in manifest.get("plugins", ())
            ):
                raise ValueError("Record replay_source_data requires the Replay plugin")
            replay_provenance = ReplayProvenanceTracker(manifest)
            self._replay_provenance = replay_provenance
            capture_plan = build_observation_capture_plan(
                config,
                manifest,
                locked_channels=_locked_observation_demand(self._binding),
                encoded_media_channels=encoded_media_channels,
            )
            observations = None
            if capture_plan.observation_channels:
                observations = self._require_service(context, "observations")
                _validate_observation_scope(observations, capture_plan)

            critical_config = config.queues[LaneName.CRITICAL]
            lifecycle_subscription = lifecycle.subscribe(
                capacity=critical_config.max_items,
                max_item_bytes=1_048_576,
                replay_history=True,
                from_record_sequence=1,
            )
            self._subscriptions.append(lifecycle_subscription)
            control_subscription = control.subscribe(
                capacity=critical_config.max_items,
                max_item_bytes=min(16_777_216, critical_config.max_bytes),
                overload="fail_run",
            )
            self._subscriptions.append(control_subscription)
            event_subscription = events.subscribe(
                capacity=critical_config.max_items,
                max_item_bytes=1_048_576,
                overload="fail_run",
                topics=(),
                replay_history=True,
                from_record_sequence=1,
            )
            self._subscriptions.append(event_subscription)
            fluid_subscription = None
            if fluid is not None:
                self._tracker.enable_fluid()
                fluid_subscription = fluid.subscribe(
                    capacity=critical_config.max_items,
                )
                self._subscriptions.append(fluid_subscription)
            render_state_subscription = None
            if render_state is not None:
                self._tracker.enable_render_state()
                render_state_rate_hz = max(
                    config.streams.render_state.rate_hz if config.streams.render_state.enabled else 0.0,
                    config.streams.geometry.rate_hz if config.streams.geometry.enabled else 0.0,
                )
                render_state_subscription = render_state.subscribe(
                    capacity=critical_config.max_items,
                    rate_hz=render_state_rate_hz,
                    **({} if geometry_bundle is None else {
                        "geometry_ids": geometry_bundle.geometry_ids,
                        "geometry_rate_hz": config.streams.geometry.rate_hz,
                    }),
                )
                self._subscriptions.append(render_state_subscription)
            observation_subscription = None
            if observations is not None:
                if capture_plan.requires_channel_capture:
                    observation_subscription = observations.subscribe_channels(
                        capacity=_channel_subscription_capacity(config, capture_plan),
                        overflow=SubscriptionOverflowPolicy.DISCONNECT,
                        replay_history=True,
                        from_record_sequence=1,
                    )
                else:
                    observation_subscription = observations.subscribe(
                        capacity=config.queues[LaneName.NUMERIC].max_items,
                        overflow=SubscriptionOverflowPolicy.DISCONNECT,
                        replay_history=True,
                        from_record_sequence=1,
                    )
                self._subscriptions.append(observation_subscription)
            media_subscription = None
            if media is not None:
                media_subscription = media.subscribe(
                    capacity=config.queues[LaneName.MEDIA].max_items,
                    overflow=SubscriptionOverflowPolicy.DISCONNECT,
                    replay_history=True,
                    from_record_sequence=1,
                )
                self._subscriptions.append(media_subscription)

            transaction = output.begin_primary(
                config.output_name,
                "fastsim-recording/1",
                f"{self._binding.instance}:record-primary:1",
            )
            self._transaction = transaction
            expected_output_integrity = "structural" if config.integrity == "structural" else "sha256"
            if transaction.integrity != expected_output_integrity:
                raise RecordConfigurationError(
                    f"Record config.integrity={config.integrity!r} requires Core "
                    f"RunOutputPolicy(integrity={expected_output_integrity!r})"
                )
            write_lease = transaction.open_stream()
            self._write_lease = write_lease

            streams = self._build_streams(
                capture_plan,
                fluid_enabled=fluid_subscription is not None,
                render_state_enabled=render_state_subscription is not None,
            )
            lanes = self._build_lanes(config, streams)
            worker = RecordWorker(
                lease=write_lease,
                lanes=tuple(lanes.values()),
                streams=streams,
                manifest=manifest,
                batching=config.batching,
                assets=appearance_assets + (() if geometry_bundle is None else geometry_bundle.assets),
                integrity=config.integrity,
                compression=config.compression,
                limits=config.limits,
                replay_source_data=replay_provenance.merge_request if config.replay_source_data else None,
                replay_observation_overrides=config.replay_observation_overrides,
                name=f"fastsim-record-writer-{self._binding.instance}",
            )
            self._config = config
            self._lanes = lanes
            self._stream_lanes = {stream.stream_id: lanes[stream.lane] for stream in streams}
            self._worker = worker

            pumps = [
                self._pump(
                    SOURCE_LIFECYCLE,
                    lifecycle_subscription,
                    translate_lifecycle,
                    capacity_items=critical_config.max_items,
                    max_item_bytes=1_048_576,
                ),
                self._pump(
                    SOURCE_CONTROL,
                    control_subscription,
                    ControlTranslator(),
                    capacity_items=critical_config.max_items,
                    max_item_bytes=min(16_777_216, critical_config.max_bytes),
                ),
                self._pump(
                    SOURCE_EVENTS,
                    event_subscription,
                    EventTranslator(replay_provenance),
                    capacity_items=critical_config.max_items,
                    max_item_bytes=1_048_576,
                ),
            ]
            if fluid_subscription is not None:
                pumps.append(
                    self._pump(
                        SOURCE_FLUID,
                        fluid_subscription,
                        FluidTranslator(),
                        capacity_items=critical_config.max_items,
                        max_item_bytes=None,
                    )
                )
            if render_state_subscription is not None:
                pumps.append(
                    self._pump(
                        SOURCE_RENDER_STATE,
                        render_state_subscription,
                        RenderStateTranslator(
                            geometry_ids=None if geometry_bundle is None else geometry_bundle.geometry_ids,
                            world_frame_id=None if geometry_bundle is None else geometry_bundle.world_frame_id,
                            render_state_enabled=config.streams.render_state.enabled,
                            render_state_rate_hz=config.streams.render_state.rate_hz,
                            geometry_enabled=config.streams.geometry.enabled,
                            geometry_rate_hz=config.streams.geometry.rate_hz,
                        ),
                        capacity_items=critical_config.max_items,
                        max_item_bytes=None,
                    )
                )
            if observation_subscription is not None:
                observation_translator: ObservationChannelTranslator | ObservationTranslator
                if capture_plan.requires_channel_capture:
                    observation_translator = ObservationChannelTranslator(capture_plan)
                    self._observation_translator = observation_translator
                    observation_capacity = _channel_subscription_capacity(config, capture_plan)
                else:
                    observation_translator = ObservationTranslator(capture_plan.observation_channels)
                    observation_capacity = config.queues[LaneName.NUMERIC].max_items
                pumps.append(
                    self._pump(
                        SOURCE_OBSERVATIONS,
                        observation_subscription,
                        observation_translator,
                        capacity_items=observation_capacity,
                        max_item_bytes=None,
                    )
                )
            if media_subscription is not None:
                pumps.append(
                    self._pump(
                        SOURCE_MEDIA,
                        media_subscription,
                        MediaTranslator(capture_plan, media_descriptors),
                        capacity_items=config.queues[LaneName.MEDIA].max_items,
                        max_item_bytes=None,
                    )
                )
            self._pumps = pumps
            worker.start()
            if not await _wait_predicate(lambda: worker.wait_ready(0.0), 5.0):
                raise RuntimeError("Record writer did not become ready")
            if worker.failure is not None:
                raise RuntimeError(worker.failure.message)
            for pump in pumps:
                pump.start()
            # Registration is deliberately the final fallible acquisition. The
            # frozen handle has no cancellation method; after a successful
            # registration prepare performs only local assignments and returns.
            finalizer = lifecycle.register_finalizer(
                FinalizerRegistrationRequest(
                    finalizer_id=f"{self._binding.instance}:record-finalizer:1",
                    required=True,
                    requested_timeout_s=config.finalize.requested_timeout_s,
                )
            )
            self._finalizer = finalizer
            self._lifecycle = lifecycle
            self._prepared = True
        except BaseException as error:
            if self._capture_failure() is None:
                self._failures.fail(error, stage="plugin.prepare")
            await self._cleanup_prepare_failure()
            raise

    async def start(self) -> None:
        if not self._prepared or self._closed:
            raise PluginContractError("Record plugin must be prepared before start")
        tracker = self._replay_provenance
        if tracker is not None and tracker.has_replay:
            # All producers prepare before any start. Drain their authenticated
            # prepared event before permitting capture or Replay execution.
            if not await _wait_predicate(lambda: tracker.prepared_seen, 5.0):
                raise PluginContractError("Replay did not publish prepared provenance before start")
            if self._config.replay_source_data:
                tracker.merge_request()
            elif tracker.source_data_enabled:
                raise PluginContractError("Replay retained_frames requires Record replay_source_data=true")
        self._started = True
        self._failure_monitor = asyncio.create_task(
            self._monitor_capture_failure(),
            name=f"fastsim-record-failure-monitor-{self._binding.instance}",
        )

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Record stop reason is invalid")
        async with self._stop_lock:
            if self._stopped:
                return
            await self._stop_failure_monitor()
            finalizer = self._finalizer
            if finalizer is None:
                self._stopped = True
                return
            timeout = _effective_timeout(finalizer)
            deadline = time.monotonic() + timeout
            try:
                self._stop_stage = "await_capture_cut"
                await self._await_capture_cut(deadline)
                cut = self._tracker.cut
                if cut is None:
                    raise RuntimeError("Record did not receive TerminalSemanticCut")
                self._stop_stage = "close_pumps"
                await self._close_pumps(deadline)
                if self._observation_translator is not None:
                    self._stop_stage = "observation_terminal_validate"
                    self._observation_translator.validate_terminal()
                worker = self._require_worker()
                self._stop_stage = "worker_finalize_request"
                worker.request_finalize(
                    last_record_sequence=cut.record_sequence,
                    completion=self._footer_completion(reason),
                )
                self._stop_stage = "wait_written"
                if not await _wait_predicate(lambda: worker.wait_written(0.0), _remaining(deadline)):
                    raise TimeoutError("Record writer finalize timed out")
                if worker.failure is not None:
                    raise RuntimeError(worker.failure.message)
                transaction = self._require_transaction()
                self._stop_stage = "transaction_seal"
                transaction.seal(self._write_lease)
                try:
                    self._stop_stage = "open_readback"
                    open_readback = transaction.open_readback
                    confirm_validation = transaction.confirm_validation
                except AttributeError as error:
                    raise RuntimeError("run.output lacks the required opaque readback validation capability") from error
                readback = open_readback()
                self._stop_stage = "provide_readback"
                worker.provide_readback(readback)
                self._stop_stage = "wait_validated"
                if not await _wait_predicate(lambda: worker.wait_validated(0.0), _remaining(deadline)):
                    raise TimeoutError("Record readback validation timed out")
                self._stop_stage = "join_worker"
                worker.join(_remaining(deadline))
                if worker.is_alive:
                    raise TimeoutError("Record writer did not stop after readback")
                if worker.failure is not None:
                    raise RuntimeError(worker.failure.message)
                summary = worker.summary
                if summary is None:
                    raise RuntimeError("Record writer summary is unavailable")
                validation_receipt = worker.validation_receipt
                if validation_receipt is None:
                    raise RuntimeError("Record readback validation receipt is unavailable")
                self._stop_stage = "confirm_validation"
                confirm_validation(readback, validation_receipt)
                self._stop_stage = "transaction_commit"
                receipt = transaction.commit()
                self._commit_receipt = receipt
                status = "degraded" if summary.primary_integrity == "degraded" else "succeeded"
                self._stop_stage = "finalizer_complete"
                finalizer.complete(
                    FinalizerResult(
                        finalizer_id=f"{self._binding.instance}:record-finalizer:1",
                        status=status,
                        reason_code="RECORD_COMMITTED",
                        summary=_summary_mapping(summary),
                        output_commit_receipts=(receipt,),
                    )
                )
                self._stop_stage = "complete"
            except asyncio.CancelledError:
                # The host hook deadline cancels this coroutine before the
                # ordinary failure path can report its causal stage. Capture
                # the bounded worker state before cancellation changes it.
                logging.getLogger(__name__).error(
                    "Record stop cancelled: stop_stage=%s worker=%s",
                    self._stop_stage,
                    None if self._worker is None else self._worker.diagnostics(),
                )
                self._cancel_pipeline()
                raise
            except Exception as error:
                await self._finalize_failed(finalizer, error, deadline)
            self._stopped = True

    async def close(self) -> None:
        if self._closed:
            return
        await self._stop_failure_monitor()
        for pump in self._pumps:
            pump.close()
        for pump in self._pumps:
            pump.join(0.5)
        worker = self._worker
        if worker is not None and worker.is_alive:
            worker.cancel()
            worker.join(1.0)
        if not self._stopped and self._transaction is not None:
            with suppress(BaseException):
                self._transaction.abort("RECORD_CLOSED_WITHOUT_FINALIZE")
        self._closed = True

    async def _monitor_capture_failure(self) -> None:
        """Submit one Core-owned failure intent after an enabled Record failure.

        This task exists only for an enabled Record instance.  It performs no
        serialization, hashing, compression, filesystem work, or capacity wait.
        """

        while not self._stopped and not self._closed:
            failure = self._capture_failure()
            if failure is None:
                await asyncio.sleep(0.02)
                continue
            if self._failure_completion_requested:
                return
            self._failure_completion_requested = True
            lifecycle = self._lifecycle
            if lifecycle is None:
                return
            self._capture_lifecycle_completion_snapshot()
            first_failure = self._failures.diagnostic
            request = RunCompletionRequest(
                request_id=f"{self._binding.instance}:record-capture-failed",
                outcome="failed",
                reason_code="RECORD_CAPTURE_FAILED",
                summary={
                    "error_type": type(failure).__name__,
                    "message": (str(failure) or type(failure).__name__)[:1024],
                    "first_failure": None if first_failure is None else first_failure.to_mapping(),
                    "record_diagnostics": self._diagnostics_snapshot(),
                },
            )
            self._failure_completion_request = _completion_request_mapping(request)
            try:
                receipt = lifecycle.request_completion(request)
                if inspect.isawaitable(receipt):
                    receipt = await receipt
                self._failure_completion_receipt = receipt
                self._capture_lifecycle_completion_snapshot()
            except Exception as error:
                self._failure_completion_error = exception_mapping(error)
                self._capture_lifecycle_completion_snapshot()
                # A concurrent completion may already have closed admission.  The
                # required finalizer still reports this latched failure, so Core
                # cannot publish a false successful outcome.
                return
            return

    def _capture_failure(self) -> BaseException | None:
        failure = self._failures.error
        if failure is not None:
            return failure
        for lane in self._lanes.values():
            lane_failure = lane.failure
            if lane_failure is not None:
                self._failures.fail(
                    lane_failure,
                    stage="lane.failure",
                    lane=lane.name.value,
                )
                return self._failures.error
        worker = self._worker
        if worker is not None and worker.failure is not None:
            failure = RuntimeError(worker.failure.message)
            stage = worker.failure_stage
            self._failures.fail(
                failure,
                stage="worker" if stage is None else f"worker.{stage}",
            )
            return self._failures.error
        return None

    async def _stop_failure_monitor(self) -> None:
        task = self._failure_monitor
        self._failure_monitor = None
        if task is None or task.done():
            return
        task.cancel()
        with suppress(asyncio.CancelledError):
            await task

    def _cancel_pipeline(self) -> None:
        for pump in self._pumps:
            pump.close()
        worker = self._worker
        if worker is not None and worker.is_alive:
            worker.cancel()
            worker.join(0.0)

    def _validate_phase_02b_shape(self, config: RecordConfig) -> None:
        if not (config.streams.lifecycle and config.streams.events and config.streams.control):
            raise RecordConfigurationError(
                "Record source masking is not yet config-derived; lifecycle/events/control must remain true"
            )
        non_unit_cadence = any(
            selection.every_n_samples != 1 for selection in config.streams.observations.values()
        ) or any(selection.every_n_samples != 1 for selection in config.streams.cameras.values())
        if non_unit_cadence:
            raise RecordConfigurationError(
                "every_n_samples must be 1; capture cadence is locked by runtime.sensor_hz before "
                "global observation sequence allocation"
            )
        if not config.finalize.preserve_incomplete:
            raise RecordConfigurationError(
                "discarding incomplete output requires a trusted run.output policy seam and is not yet connected"
            )
        if config.finalize.postprocessors:
            raise RecordConfigurationError(
                "Record postprocessors are schema-reserved but are not connected in this staged release"
            )

    @staticmethod
    def _require_service(context: PluginRuntimeContext, name: str) -> Any:
        service = context.services.require(name)
        if getattr(service, "service_id", None) != _SERVICE_IDS[name]:
            raise PluginContractError(f"Record service {name!r} has an incompatible service_id")
        return service

    def _build_streams(
        self,
        capture_plan: ObservationCapturePlan,
        *,
        fluid_enabled: bool = False,
        render_state_enabled: bool = False,
    ) -> tuple[StreamSpec, ...]:
        streams: list[StreamSpec] = [lifecycle_stream(), plugin_event_stream(), *control_streams()]
        if fluid_enabled:
            streams.append(fluid_emission_stream())
        if render_state_enabled:
            streams.extend((render_state_stream(), render_state_cadence_stream()))
        streams.extend(capture_plan.streams)
        return tuple(streams)

    @staticmethod
    def _build_lanes(config: RecordConfig, streams: tuple[StreamSpec, ...]) -> dict[LaneName, BoundedLane]:
        result: dict[LaneName, BoundedLane] = {}
        for lane in LaneName:
            selected = tuple(stream for stream in streams if stream.lane is lane)
            if not selected:
                continue
            queue = config.queues[lane]
            result[lane] = BoundedLane(
                lane,
                max_items=queue.max_items,
                max_bytes=queue.max_bytes,
                overload=queue.overload,
                all_streams_optional=bool(selected) and all(not stream.required for stream in selected),
            )
        return result

    def _pump(
        self,
        source: str,
        subscription: Any,
        translate: Any,
        *,
        capacity_items: int,
        max_item_bytes: int | None,
    ) -> CapturePump:
        return CapturePump(
            name=f"fastsim-record-{source}-{self._binding.instance}",
            source=source,
            subscription=subscription,
            translate=translate,
            lane_for=self._lane_for,
            tracker=self._tracker,
            failures=self._failures,
            notify_writer=lambda: self._require_worker().notify(),
            capacity_items=capacity_items,
            max_item_bytes=max_item_bytes,
        )

    def _lane_for(self, stream_id: str) -> BoundedLane:
        try:
            return self._stream_lanes[stream_id]
        except KeyError as error:
            raise RuntimeError(f"capture source selected undeclared Record stream {stream_id!r}") from error

    async def _await_capture_cut(self, deadline: float) -> None:
        while not self._tracker.wait_ready(0.0):
            failure = self._failures.error
            if failure is not None:
                raise RuntimeError(str(failure)) from failure
            worker = self._require_worker()
            if worker.failure is not None:
                raise RuntimeError(worker.failure.message)
            if _remaining(deadline) <= 0.0:
                raise TimeoutError("Record timed out waiting for capture through TerminalSemanticCut")
            await asyncio.sleep(min(0.005, _remaining(deadline)))

    async def _close_pumps(self, deadline: float) -> None:
        for pump in self._pumps:
            pump.close()
        for pump in self._pumps:
            pump.join(_remaining(deadline))
            if pump.is_alive:
                raise TimeoutError("Record source pump did not stop within finalizer budget")

    async def _finalize_failed(self, finalizer: Any, error: BaseException, deadline: float) -> None:
        worker_state = None if self._worker is None else self._worker.diagnostics()
        logging.getLogger(__name__).error(
            "Record finalization failed: error_type=%s message=%s stop_stage=%s worker_failure_stage=%s",
            type(error).__name__, (str(error) or type(error).__name__)[:1024], self._stop_stage,
            None if worker_state is None else worker_state.get("failure_stage"),
            exc_info=(type(error), error, error.__traceback__),
        )
        if self._capture_failure() is None:
            self._failures.fail(error, stage=f"plugin.stop.{self._stop_stage}")
        for pump in self._pumps:
            pump.close()
        worker = self._worker
        if worker is not None and worker.is_alive:
            worker.cancel()
            worker.join(max(0.0, min(1.0, _remaining(deadline))))
        transaction = self._transaction
        if transaction is not None and (worker is None or not worker.is_alive):
            with suppress(BaseException):
                transaction.abort("RECORD_FINALIZE_FAILED")
        self._capture_lifecycle_completion_snapshot()
        finalizer.complete(
            FinalizerResult(
                finalizer_id=f"{self._binding.instance}:record-finalizer:1",
                status="failed",
                reason_code="RECORD_FINALIZE_FAILED",
                summary={
                    "error_type": type(error).__name__,
                    "message": (str(error) or type(error).__name__)[:1024],
                    "record_diagnostics": self._diagnostics_snapshot(),
                },
                output_commit_receipts=(),
            )
        )

    def _capture_lifecycle_completion_snapshot(self) -> None:
        lifecycle = self._lifecycle
        if lifecycle is None:
            return
        try:
            snapshot = lifecycle.snapshot
            if callable(snapshot):
                snapshot = snapshot()
            self._lifecycle_completion_snapshot = _lifecycle_completion_mapping(snapshot)
        except BaseException as error:
            self._lifecycle_completion_snapshot = {"unavailable": exception_mapping(error)}

    def _diagnostics_snapshot(self) -> dict[str, object]:
        first_failure = self._failures.diagnostic
        worker = self._worker
        lanes = {
            name.value: portable_diagnostic(lane.metrics())
            for name, lane in sorted(self._lanes.items(), key=lambda item: item[0].value)
        }
        lifecycle_snapshot = self._lifecycle_completion_snapshot
        winner = None if lifecycle_snapshot is None else lifecycle_snapshot.get("winning_request")
        return {
            "schema": "fastsim-record-diagnostics/1",
            "state": {
                "prepared": self._prepared,
                "started": self._started,
                "stopped": self._stopped,
                "closed": self._closed,
                "stop_stage": self._stop_stage,
            },
            "first_failure": None if first_failure is None else first_failure.to_mapping(),
            "pumps": [portable_diagnostic(pump.diagnostics()) for pump in self._pumps],
            "subscriptions": {
                "configured": len(self._subscriptions),
                "pump_count": len(self._pumps),
            },
            "tracker": portable_diagnostic(self._tracker.diagnostics()),
            "lanes": lanes,
            "worker": None if worker is None else portable_diagnostic(worker.diagnostics()),
            "completion": {
                "requested": self._failure_completion_requested,
                "request": portable_diagnostic(self._failure_completion_request),
                "receipt": portable_diagnostic(self._failure_completion_receipt),
                "request_error": portable_diagnostic(self._failure_completion_error),
                "winner": portable_diagnostic(winner),
                "lifecycle_snapshot": portable_diagnostic(lifecycle_snapshot),
            },
        }

    def _footer_completion(self, reason: PluginStopReason) -> Mapping[str, object]:
        result: dict[str, object] = {
            "status": _completion_status(reason),
            "stop_reason": reason.value,
        }
        provenance = self._replay_provenance
        if provenance is not None and provenance.value is not None:
            result["replay"] = provenance.value
        return MappingProxyType(result)

    async def _cleanup_prepare_failure(self) -> None:
        for pump in self._pumps:
            pump.close()
        for subscription in self._subscriptions:
            with suppress(BaseException):
                subscription.close()
        for pump in self._pumps:
            with suppress(RuntimeError):
                pump.join(1.0)
        worker = self._worker
        if worker is not None and worker.is_alive:
            worker.cancel()
            worker.join(1.0)
        if self._transaction is not None:
            with suppress(BaseException):
                self._transaction.abort("RECORD_PREPARE_FAILED")

    def _require_worker(self) -> RecordWorker:
        if self._worker is None:
            raise RuntimeError("Record writer is unavailable")
        return self._worker

    def _require_transaction(self) -> Any:
        if self._transaction is None:
            raise RuntimeError("Record output transaction is unavailable")
        return self._transaction


def _effective_timeout(finalizer: object) -> float:
    value = getattr(finalizer, "effective_timeout_s", None)
    if not isinstance(value, int | float) or isinstance(value, bool) or float(value) <= 0.0:
        raise RuntimeError("Record finalizer handle lacks a positive effective_timeout_s")
    return float(value)


def _remaining(deadline: float) -> float:
    return max(0.0, deadline - time.monotonic())


async def _wait_predicate(predicate: Any, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            return False
        await asyncio.sleep(0.001)
    return True


def _completion_status(reason: PluginStopReason) -> str:
    return {
        PluginStopReason.COMPLETED: "complete",
        PluginStopReason.FAILED: "failed",
        PluginStopReason.RUNTIME_STOPPED: "stopped",
        PluginStopReason.SUPERSEDED: "cancelled",
    }[reason]


def _completion_request_mapping(request: RunCompletionRequest) -> Mapping[str, object]:
    outcome = getattr(request.outcome, "value", request.outcome)
    return {
        "request_id": request.request_id,
        "outcome": str(outcome),
        "reason_code": request.reason_code,
    }


def _lifecycle_completion_mapping(snapshot: object) -> Mapping[str, object]:
    raw_winner = getattr(snapshot, "winning_request", None)
    if raw_winner is None:
        raw_winner = getattr(snapshot, "winner", None)
    projected_winner = portable_diagnostic(raw_winner)
    if isinstance(projected_winner, dict):
        projected_winner.pop("summary", None)
    final_outcome = portable_diagnostic(getattr(snapshot, "final_outcome", None))
    return {
        "schema": str(getattr(snapshot, "schema", "unavailable")),
        "completion_state": str(
            getattr(snapshot, "completion_state", getattr(snapshot, "state", "unavailable"))
        ),
        "runtime_state": portable_diagnostic(getattr(snapshot, "runtime_state", None)),
        "application_state": portable_diagnostic(getattr(snapshot, "application_state", None)),
        "winning_request": projected_winner,
        "final_outcome": final_outcome,
    }


def _summary_mapping(summary: WriterSummary) -> Mapping[str, Any]:
    return MappingProxyType(
        {
            "bytes_written": summary.bytes_written,
            "batch_count": summary.batch_count,
            "command_replayable": summary.command_replayable,
            "gap_count": summary.gap_count,
            "integrity_profile": summary.integrity_profile,
            "last_record_sequence": summary.last_record_sequence,
            "lane_metrics": summary.lane_metrics,
            "payload_bytes": summary.payload_bytes,
            "primary_integrity": summary.primary_integrity,
            "record_count": summary.record_count,
            "timing": {
                "batch_write_elapsed_s": summary.batch_write_elapsed_s,
                "finalize_write_elapsed_s": summary.finalize_write_elapsed_s,
                "readback_validation_elapsed_s": summary.readback_validation_elapsed_s,
            },
        }
    )


def _manifest_mapping(value: object) -> Mapping[str, Any]:
    def project(item: object) -> Any:
        if item is None or type(item) in {bool, int, float, str, bytes}:
            return item
        if isinstance(item, Enum):
            return project(item.value)
        if dataclasses.is_dataclass(item) and not isinstance(item, type):
            return {field.name: project(getattr(item, field.name)) for field in dataclasses.fields(item)}
        if isinstance(item, Mapping):
            return {str(key): project(nested) for key, nested in item.items()}
        if isinstance(item, tuple | list):
            return [project(nested) for nested in item]
        raise TypeError(f"Run manifest contains unsupported value {type(item).__name__}")

    projected = project(value)
    if not isinstance(projected, Mapping):
        raise TypeError("run.manifest must return a mapping or frozen dataclass")
    return projected


def _channel_subscription_capacity(config: RecordConfig, plan: ObservationCapturePlan) -> int:
    raw_routes = tuple(route for channel, route in plan.routes.items() if channel in plan.observation_channels)
    active_lanes = {route.lane for route in raw_routes}
    capacities = [config.queues[lane].max_items for lane in active_lanes]
    if not capacities:
        raise ObservationChannelConfigurationError("observation capture plan has no active lanes")
    bootstrap_floor = min(65_536, len(raw_routes) + 1)
    return max(bootstrap_floor, min(capacities))


def _validate_observation_scope(observations: object, plan: ObservationCapturePlan) -> None:
    channels = getattr(observations, "channels", None)
    if not isinstance(channels, tuple | list) or any(type(channel) is not str for channel in channels):
        raise ObservationChannelConfigurationError("observations service has no exact scoped channel catalog")
    if len(channels) != len(set(channels)) or frozenset(channels) != plan.observation_channels:
        raise ObservationChannelConfigurationError(
            "Record capture plan differs from its locked observations service scope"
        )


def _locked_observation_demand(binding: PluginBinding) -> tuple[str, ...] | None:
    raw = binding.requirements.get("observation_demand")
    if raw is None:
        return None
    if not isinstance(raw, tuple | list) or any(type(channel) is not str or not channel for channel in raw):
        raise ObservationChannelConfigurationError("plugin binding has malformed locked observation demand")
    return tuple(cast(str, channel) for channel in raw)


__all__ = ("RecordPlugin",)
