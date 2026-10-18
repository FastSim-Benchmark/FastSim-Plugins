"""Stable Model Host: canonical observation -> adapter -> transport -> control."""

from __future__ import annotations

import asyncio
import inspect
import threading
import time
from collections.abc import Awaitable, Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from dataclasses import dataclass, replace
from typing import TypeVar, cast

from fastsim.control import ChunkResult, ChunkStatus, ControlContext
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim.runtime import Freshness
from fastsim_control_producer import (
    ControlProducerKernel,
    ExecutionHandle,
    GenerationToken,
    ProducerKernelOptions,
    ProducerLifecycle,
    ProducerState,
)
from fastsim_control_source_spi import ControlIntentBatch, ObservationView
from fastsim_model_adapter_spi import ModelSemanticAdapter, negotiate_model_components
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse, ModelTransport, validate_response_basis

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .config import ModelHostConfig
from .discovery import (
    InstalledModelComponentLoader,
    ModelComponentLoader,
    verify_adapter_lock,
    verify_transport_lock,
)
from .projection import lower_intent_batch, project_observation_view

_TERMINAL = frozenset(
    {
        ChunkStatus.SUCCEEDED,
        ChunkStatus.CANCELLED,
        ChunkStatus.PREEMPTED,
        ChunkStatus.EXPIRED,
        ChunkStatus.REJECTED,
        ChunkStatus.FAILED,
    }
)
_TRANSPORT_LIFECYCLE_TIMEOUT_S = 5.0
_TRANSPORT_CANCEL_TIMEOUT_S = 1.0
_TASK_CANCEL_GRACE_S = 0.05

_T = TypeVar("_T")


@dataclass(frozen=True, slots=True)
class ModelHostStatus:
    lifecycle: str
    configured: bool
    connection: str
    generation: int | None
    last_observation_id: str | None
    last_request_id: str | None
    last_response_id: str | None
    last_response_request_id: str | None
    last_remote_produced_monotonic_ns: int | None
    last_transport_received_monotonic_ns: int | None
    active_chunk_id: str | None
    requests: int
    responses: int
    submitted_chunks: int
    admitted_chunks: int
    preempted_chunks: int
    completed_chunks: int
    rejected_chunks: int
    stale_responses: int
    progress_overruns: int
    max_inflight_requests: int
    inflight_requests: int
    last_inference_latency_ms: float | None
    last_error_code: str | None
    last_terminal_status: str | None
    last_terminal_applied_frames: int | None
    last_preempted_chunk_id: str | None
    last_preempted_applied_frames: int | None
    last_preempted_planned_frames: int | None
    active_orphaned_tasks: int
    orphaned_tasks_total: int
    cleanup_failures: tuple[str, ...]


@dataclass(slots=True)
class _MutableStatus:
    connection: str = "disconnected"
    generation: int | None = None
    last_observation_id: str | None = None
    last_request_id: str | None = None
    last_response_id: str | None = None
    last_response_request_id: str | None = None
    last_remote_produced_monotonic_ns: int | None = None
    last_transport_received_monotonic_ns: int | None = None
    active_chunk_id: str | None = None
    requests: int = 0
    responses: int = 0
    submitted_chunks: int = 0
    admitted_chunks: int = 0
    preempted_chunks: int = 0
    completed_chunks: int = 0
    rejected_chunks: int = 0
    stale_responses: int = 0
    progress_overruns: int = 0
    inflight_requests: int = 0
    last_inference_latency_ms: float | None = None
    last_error_code: str | None = None
    last_terminal_status: str | None = None
    last_terminal_applied_frames: int | None = None
    last_preempted_chunk_id: str | None = None
    last_preempted_applied_frames: int | None = None
    last_preempted_planned_frames: int | None = None
    orphaned_tasks_total: int = 0
    cleanup_failures: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class _InferenceCycle:
    basis: ControlContext
    generation_token: GenerationToken
    batch: ControlIntentBatch
    latest_context: ControlContext


@dataclass(frozen=True, slots=True)
class _GenerationReset:
    context: ControlContext
    generation_token: GenerationToken


@dataclass(frozen=True, slots=True)
class _ProgressTrigger:
    context: ControlContext
    generation_token: GenerationToken


class ModelProgressOverrun(RuntimeError):
    pass


class ModelSequentialChunkFailed(RuntimeError):
    """A sequential model chunk terminated before completing its horizon."""


class ModelObservationTimeout(TimeoutError):
    """Required observations did not become usable within the configured budget."""


class _LateResultDisposed(RuntimeError):
    pass


class _LateResultDisposalFailed(RuntimeError):
    pass


class ModelPlugin:
    """The only Model layer that owns FastSim authority and canonical Chunk lowering."""

    __slots__ = (
        "_active",
        "_adapter",
        "_adapter_closed",
        "_binding",
        "_config",
        "_kernel",
        "_legacy_lifecycle",
        "_loader",
        "_optional_observation_channels",
        "_orphaned_tasks",
        "_owned_tasks",
        "_physics",
        "_physics_hold",
        "_publish",
        "_request_codec",
        "_response_codec",
        "_status",
        "_stop_requested",
        "_sync_executor",
        "_transport",
        "_worker",
    )

    def __init__(self, binding: PluginBinding, *, loader: ModelComponentLoader | None = None) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Model plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("Model plugin binding does not match its component contract")
        try:
            config = ModelHostConfig.from_mapping(binding.config)
        except ValueError as error:
            raise PluginContractError(f"invalid Model Host config: {error}") from error
        self._physics = None
        self._physics_hold = None
        self._publish = None
        self._binding = binding
        self._config = config
        self._loader = InstalledModelComponentLoader() if loader is None else loader
        if not isinstance(self._loader, ModelComponentLoader):
            raise PluginContractError("Model plugin component loader is invalid")
        self._legacy_lifecycle = ProducerLifecycle()
        self._kernel: ControlProducerKernel | None = None
        self._adapter: ModelSemanticAdapter | None = None
        self._transport: ModelTransport | None = None
        self._worker: asyncio.Task[None] | None = None
        self._stop_requested = asyncio.Event()
        self._status = _MutableStatus()
        self._adapter_closed = False
        self._active: ExecutionHandle | None = None
        self._request_codec: str | None = None
        self._response_codec: str | None = None
        self._optional_observation_channels: tuple[str, ...] = ()
        self._owned_tasks: set[asyncio.Task[object]] = set()
        self._orphaned_tasks: set[asyncio.Task[object]] = set()
        self._sync_executor: ThreadPoolExecutor | None = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix=f"fastsim-model-sync-{binding.instance}",
        )

    @property
    def state(self) -> ProducerState:
        kernel = self._kernel
        return self._legacy_lifecycle.snapshot.state if kernel is None else kernel.state

    @property
    def status(self) -> ModelHostStatus:
        status = self._status
        return ModelHostStatus(
            lifecycle=self.state.value,
            configured=self._config is not None,
            connection=status.connection,
            generation=status.generation,
            last_observation_id=status.last_observation_id,
            last_request_id=status.last_request_id,
            last_response_id=status.last_response_id,
            last_response_request_id=status.last_response_request_id,
            last_remote_produced_monotonic_ns=status.last_remote_produced_monotonic_ns,
            last_transport_received_monotonic_ns=status.last_transport_received_monotonic_ns,
            active_chunk_id=status.active_chunk_id,
            requests=status.requests,
            responses=status.responses,
            submitted_chunks=status.submitted_chunks,
            admitted_chunks=status.admitted_chunks,
            preempted_chunks=status.preempted_chunks,
            completed_chunks=status.completed_chunks,
            rejected_chunks=status.rejected_chunks,
            stale_responses=status.stale_responses,
            progress_overruns=status.progress_overruns,
            max_inflight_requests=1,
            inflight_requests=status.inflight_requests,
            last_inference_latency_ms=status.last_inference_latency_ms,
            last_error_code=status.last_error_code,
            last_terminal_status=status.last_terminal_status,
            last_terminal_applied_frames=status.last_terminal_applied_frames,
            last_preempted_chunk_id=status.last_preempted_chunk_id,
            last_preempted_applied_frames=status.last_preempted_applied_frames,
            last_preempted_planned_frames=status.last_preempted_planned_frames,
            active_orphaned_tasks=len(self._orphaned_tasks),
            orphaned_tasks_total=status.orphaned_tasks_total,
            cleanup_failures=status.cleanup_failures,
        )

    async def wait_finished(self, timeout_s: float) -> None:
        worker = self._worker
        if worker is None:
            raise RuntimeError("Model Host has no active worker")
        await asyncio.wait_for(asyncio.shield(worker), timeout_s)

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Model runtime context differs from the factory binding")
        if self._config is None:
            self._legacy_lifecycle.prepared()
            return
        config = self._config
        if config.scheduling.pause_simulation_during_inference:
            physics = context.services.require("physics.hold")
            if getattr(physics, "service_id", None) != "fastsim.physics.hold@1":
                raise PluginContractError("inference freeze requires Core physics.hold@1 (Core >=0.1.0a45)")
            self._physics = physics
            self._publish = context.services.require("event.publish").publish
        adapter_factory = self._loader.load_adapter(config.policy)
        transport_factory = self._loader.load_transport(config.transport)
        verify_adapter_lock(config.policy, adapter_factory.descriptor)
        verify_transport_lock(config.transport, transport_factory.descriptor)
        negotiate_model_components(
            adapter_factory.descriptor,
            transport_factory.descriptor.request_codecs,
            transport_factory.descriptor.response_codecs,
        )
        adapter = await self._await_sync_external(
            lambda: adapter_factory.create(config.policy.config),
            name=f"fastsim-model-adapter-create:{self._binding.instance}",
            timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
            late_result_disposer=_dispose_unopened_component,
        )
        transport: ModelTransport | None = None
        kernel: ControlProducerKernel | None = None
        try:
            transport = await self._await_sync_external(
                lambda: transport_factory.create(config.transport.config),
                name=f"fastsim-model-transport-create:{self._binding.instance}",
                timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
                late_result_disposer=_dispose_unopened_component,
            )
            if not isinstance(adapter, ModelSemanticAdapter) or not isinstance(transport, ModelTransport):
                raise PluginContractError("selected Model subcomponents do not implement their locked SPI")
            verify_adapter_lock(config.policy, adapter.descriptor)
            verify_transport_lock(config.transport, transport.descriptor)
            request_codec, response_codec = negotiate_model_components(
                adapter.descriptor,
                transport.descriptor.request_codecs,
                transport.descriptor.response_codecs,
            )
            if transport.descriptor.max_inflight < 1:
                raise PluginContractError("selected model transport cannot satisfy max_inflight=1")
            if not transport.descriptor.supports_cancel:
                raise PluginContractError("selected model transport cannot satisfy Host reset/stop cancellation")
            authorized_channels = frozenset(config.observation_channels)
            if not set(adapter.descriptor.required_observation_channels).issubset(authorized_channels):
                raise PluginContractError("Model adapter requires observations outside the expanded Host authorization")
            selected_channels = config.policy.config.get("required_channels", ())
            if (
                not isinstance(selected_channels, (tuple, list))
                or any(type(key) is not str or not key for key in selected_channels)
                or len(set(selected_channels)) != len(selected_channels)
            ):
                raise PluginContractError("Configured adapter channels must be unique nonempty strings")
            if not set(selected_channels).issubset(authorized_channels):
                raise PluginContractError("Configured adapter channels exceed the expanded Host authorization")
            kernel = ControlProducerKernel(
                binding_instance=self._binding.instance,
                options=ProducerKernelOptions(
                    execution_timeout_s=config.scheduling.execution_timeout_s,
                    max_inflight=1,
                ),
            )
            kernel.prepare(context)
        except BaseException:
            failures: list[str] = []
            if transport is not None and isinstance(transport, ModelTransport):
                try:
                    await self._close_transport_instance(transport)
                except BaseException as error:
                    failures.append(f"prepare_transport_close:{type(error).__name__}")
            if isinstance(adapter, ModelSemanticAdapter):
                try:
                    await self._close_adapter_instance(adapter)
                except BaseException as error:
                    failures.append(f"prepare_adapter_close:{type(error).__name__}")
            if kernel is not None:
                try:
                    await kernel.close()
                except BaseException as error:
                    failures.append(f"prepare_kernel_close:{type(error).__name__}")
            self._record_cleanup_failures(failures)
            raise
        assert transport is not None and kernel is not None
        self._adapter = adapter
        self._transport = transport
        self._kernel = kernel
        self._request_codec = request_codec
        self._response_codec = response_codec
        self._optional_observation_channels = tuple(
            channel for channel in dict.fromkeys((
                *adapter.descriptor.optional_observation_channels,
                *self._required_config().policy.config.get("optional_channels", ()),
            )) if channel in authorized_channels
        )

    async def start(self) -> None:
        if self._config is None:
            self._legacy_lifecycle.started()
            return
        kernel = self._required_kernel()
        transport = self._required_transport()
        await kernel.start()
        try:
            await self._await_external(
                transport.open(),
                name=f"fastsim-model-transport-open:{self._binding.instance}",
                timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
            )
        except BaseException:
            cleanup_failures: list[str] = []
            try:
                await self._close_transport()
            except BaseException as error:
                cleanup_failures.append(f"transport_close:{type(error).__name__}")
            try:
                await kernel.stop()
            except BaseException as error:
                cleanup_failures.append(f"kernel_stop:{type(error).__name__}")
            self._record_cleanup_failures(cleanup_failures)
            raise
        self._status.connection = "connected"
        if self._required_config().scheduling.pause_simulation_during_inference:
            # Application starts producers before Runtime. If tick-zero sensors
            # are already available, own the hold before Runtime can step.
            context, _ = await kernel.observe()
            channels = self._required_config().observation_channels
            if all(
                (sample := context.observation.values.get(key)) is not None
                and sample.freshness is Freshness.FRESH and sample.value is not None
                for key in channels
            ):
                self._physics_hold = await self._physics.acquire(channels)
        self._worker = self._create_owned_task(
            self._run(),
            name=f"fastsim-model:{self._binding.instance}",
        )
        self._worker.add_done_callback(self._worker_done)

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Model stop reason is invalid")
        if self._config is None:
            if self.state is ProducerState.STARTED:
                self._legacy_lifecycle.stopped()
            return
        if self.state is ProducerState.CLOSED:
            return
        failures: list[str] = []
        self._stop_requested.set()
        worker = self._worker
        if worker is not None and not worker.done():
            worker.cancel()
            if not await self._settle_cancelled_task(worker, timeout_s=5.0):
                failures.append("worker:TimeoutError")
        if worker is None or worker.done():
            self._worker = None
        try:
            await self._close_transport()
        except BaseException as error:
            failures.append(f"transport_close:{type(error).__name__}")
        self._status.connection = "disconnected"
        kernel = self._kernel
        if kernel is not None and kernel.state in {ProducerState.STARTED, ProducerState.STOPPING}:
            try:
                await kernel.stop()
            except BaseException as error:
                failures.append(f"kernel_stop:{type(error).__name__}")
        try:
            await self._abort_physics_hold()
        except Exception as error:
            failures.append(f"physics_hold_abort:{type(error).__name__}")
        self._record_cleanup_failures(failures)
        if failures:
            raise RuntimeError(f"Model Host stop cleanup failed: {', '.join(failures)}") from None

    async def close(self) -> None:
        if self.state is ProducerState.CLOSED:
            return
        if self._config is None:
            if self.state is ProducerState.STARTED:
                self._legacy_lifecycle.stopped()
            self._legacy_lifecycle.closed()
            self._shutdown_sync_executor()
            return
        failures: list[str] = []
        if self.state in {ProducerState.STARTED, ProducerState.STOPPING}:
            try:
                await self.stop(PluginStopReason.RUNTIME_STOPPED)
            except BaseException as error:
                failures.append(f"stop:{type(error).__name__}")
        try:
            await self._close_transport()
        except BaseException as error:
            failures.append(f"transport_close:{type(error).__name__}")
        adapter = self._adapter
        if adapter is not None and not self._adapter_closed:
            try:
                await self._close_adapter_instance(adapter)
            except BaseException as error:
                failures.append(f"adapter_close:{type(error).__name__}")
            else:
                self._adapter_closed = True
        kernel = self._kernel
        if kernel is not None:
            try:
                await kernel.close()
            except BaseException as error:
                failures.append(f"kernel_close:{type(error).__name__}")
        else:
            try:
                self._legacy_lifecycle.closed()
            except BaseException as error:
                failures.append(f"lifecycle_close:{type(error).__name__}")
        self._status.connection = "closed"
        self._shutdown_sync_executor()
        self._record_cleanup_failures(failures)
        if failures:
            raise RuntimeError(f"Model Host close cleanup failed: {', '.join(failures)}") from None

    async def _run(self) -> None:
        try:
            context, update = await self._required_kernel().observe()
            if self._required_config().scheduling.pause_simulation_during_inference:
                await self._run_frozen(context, update.token)
                return
            await self._reset_adapter(context)
            if self._required_config().scheduling.mode == "sequential":
                await self._run_sequential(context, update.token)
            else:
                await self._run_receding_horizon(context, update.token)
        except asyncio.CancelledError:
            cancellation_error = await self._cancel_owned_after_worker_exit()
            if cancellation_error is not None:
                stop_error = await self._stop_kernel_after_cancel_failure()
                self._status.last_error_code = f"worker_cancelled;cancel_failed:{cancellation_error}"
                if stop_error is not None:
                    self._status.last_error_code += f";kernel_stop_failed:{stop_error}"
            await self._abort_physics_hold()
            raise
        except BaseException as error:
            if self._publish is not None:
                self._freeze_event("failed", error_type=type(error).__name__, message=str(error)[:2048])
            cancellation_error = await self._cancel_owned_after_worker_exit()
            self._status.last_error_code = type(error).__name__
            if cancellation_error is not None:
                self._status.last_error_code += f";cancel_failed:{cancellation_error}"
                stop_error = await self._stop_kernel_after_cancel_failure()
                if stop_error is not None:
                    self._status.last_error_code += f";kernel_stop_failed:{stop_error}"
            await self._abort_physics_hold()
            raise

    async def _abort_physics_hold(self):
        hold, self._physics_hold = self._physics_hold, None
        if hold is not None:
            await self._physics.abort(hold)

    def _freeze_event(self, phase, **details):
        self._publish(
            "model.inference_freeze." + phase,
            {
                "phase": phase,
                "monotonic_ns": time.monotonic_ns(),
                **details,
            },
        )

    async def _run_frozen(self, context, generation_token):
        # Warmup only: required sensors may need physics ticks to publish.
        while True:
            ready = await self._wait_for_observation(context, generation_token)
            if isinstance(ready, _GenerationReset):
                context, generation_token = ready.context, ready.generation_token
                continue
            context, generation_token = ready
            break
        self._freeze_event(
            "warmup",
            channels=list(context.observation.values),
            tick=context.observation.sim_tick,
            selected=list(self._required_config().policy.config.get("required_channels", ())),
        )
        if self._physics_hold is None:
            self._physics_hold = await self._physics.acquire(self._required_config().observation_channels)
        context, update = await self._required_kernel().observe()
        await self._reset_adapter(context)
        while not self._stop_requested.is_set():
            hold = await self._physics.snapshot(self._physics_hold)
            context, update = await self._required_kernel().observe()
            if context.generation != hold.generation or context.observation.sim_tick != hold.tick:
                raise PluginContractError("frozen observation does not match the physics boundary")
            request_id = f"{self._binding.instance}-g{context.generation}-r{self._status.requests + 1}"
            started = time.monotonic_ns()
            common = dict(
                run_id=hold.run_id,
                generation=hold.generation,
                request_id=request_id,
                physics_tick=hold.tick,
                sim_time_s=hold.sim_time_s,
            )
            self._freeze_event(
                "begin",
                **common,
                channels={
                    key: {
                        "sim_tick": sample.sim_tick,
                        "sim_time_s": sample.sim_time_s,
                        "age_sim_s": hold.sim_time_s - sample.sim_time_s,
                    }
                    for key, sample in context.observation.values.items()
                    if key in self._required_config().observation_channels
                },
            )
            selected = tuple(self._required_config().policy.config.get("required_channels", ()))
            selected += self._required_adapter().descriptor.required_observation_channels
            if any(key not in context.observation.values for key in selected):
                raise PluginContractError(
                    "freeze mode requires model sensors sampled every physics tick; set runtime.sensor_hz to physics_hz"
                )
            cycle = await self._infer(context, update.token)
            if isinstance(cycle, _GenerationReset):
                raise PluginContractError("generation changed during frozen inference; response discarded")
            handle = await self._submit_cycle(cycle, replaced=None)
            end = await self._physics.snapshot(self._physics_hold)
            if (end.tick, end.sim_time_s) != (hold.tick, hold.sim_time_s):
                raise PluginContractError("physics advanced during frozen inference")
            self._freeze_event(
                "admitted",
                **common,
                chunk_id=handle.chunk_id,
                observation_id=self._status.last_observation_id,
                freeze_wall_s=(time.monotonic_ns() - started) / 1e9,
                inference_latency_ms=self._status.last_inference_latency_ms,
                tick_delta=end.tick - hold.tick,
                sim_time_delta_s=end.sim_time_s - hold.sim_time_s,
            )
            # Authority executes only this owned, admitted chunk. The hold becomes
            # frozen again at its terminal commit, before another physics tick.
            await self._physics.execute(self._physics_hold, handle.session_id, handle.chunk_id)
            self._freeze_event("execute", **common, chunk_id=handle.chunk_id)
            result = await self._required_kernel().wait_terminal(handle)
            self._record_terminal(result)
            self._active = None
            boundary = await self._physics.snapshot(self._physics_hold)
            self._freeze_event(
                "terminal",
                run_id=boundary.run_id,
                generation=boundary.generation,
                request_id=request_id,
                chunk_id=handle.chunk_id,
                physics_tick=boundary.tick,
                sim_time_s=boundary.sim_time_s,
                applied_frames=result.applied_frames,
                planned_frames=result.planned_frames,
                status=result.status.value,
                finished_tick=result.finished_tick,
            )
            if boundary.tick != result.finished_tick:
                raise PluginContractError("physics advanced beyond the chunk terminal boundary")
            if result.status is not ChunkStatus.SUCCEEDED:
                raise ModelSequentialChunkFailed(f"frozen chunk ended {result.status.value}")
            if self._limit_reached():
                return  # retain hold until stop; no idle physics after final chunk

    async def _run_sequential(self, context: ControlContext, generation_token: GenerationToken) -> None:
        handle: ExecutionHandle | None = None
        while not self._stop_requested.is_set():
            cycle = await self._infer(context, generation_token)
            if isinstance(cycle, _GenerationReset):
                if handle is not None:
                    await self._cancel_active(handle)
                    handle = None
                context = cycle.context
                generation_token = cycle.generation_token
                await self._reset_adapter(context)
                continue
            handle = await self._submit_cycle(cycle, replaced=None)
            result = await self._required_kernel().wait_terminal(handle)
            self._record_terminal(result)
            handle = None
            if result.status is not ChunkStatus.SUCCEEDED:
                raise ModelSequentialChunkFailed(
                    f"sequential model chunk {result.chunk_id!r} ended {result.status.value} "
                    f"({result.reason_code or 'unspecified'}): "
                    f"applied {result.applied_frames}/{result.planned_frames} frames"
                )
            if self._limit_reached():
                return
            context, update = await self._required_kernel().observe()
            generation_token = update.token
            if update.changed:
                await self._reset_adapter(context)

    async def _run_receding_horizon(self, context: ControlContext, generation_token: GenerationToken) -> None:
        handle: ExecutionHandle | None = None
        while not self._stop_requested.is_set():
            cycle = await self._infer(context, generation_token)
            if isinstance(cycle, _GenerationReset):
                if handle is not None:
                    await self._cancel_active(handle)
                    handle = None
                context = cycle.context
                generation_token = cycle.generation_token
                await self._reset_adapter(context)
                continue
            handle = await self._submit_cycle(cycle, replaced=handle)
            if self._limit_reached():
                result = await self._required_kernel().wait_terminal(handle)
                self._record_terminal(result)
                return
            trigger = await self._wait_for_progress_trigger(handle, cycle.latest_context)
            if isinstance(trigger, _GenerationReset):
                await self._cancel_active(handle)
                handle = None
                context = trigger.context
                generation_token = trigger.generation_token
                await self._reset_adapter(context)
                continue
            context = trigger.context
            generation_token = trigger.generation_token

    async def _infer(
        self,
        context: ControlContext,
        generation_token: GenerationToken,
    ) -> _InferenceCycle | _GenerationReset:
        ready = await self._wait_for_observation(context, generation_token)
        if isinstance(ready, _GenerationReset):
            return ready
        context, generation_token = ready
        adapter = self._required_adapter()
        transport = self._required_transport()
        kernel = self._required_kernel()
        descriptor = adapter.descriptor
        view = project_observation_view(
            context,
            required_channels=tuple(
                dict.fromkeys(
                    (
                        *descriptor.required_observation_channels,
                        *self._required_config().policy.config.get("required_channels", ()),
                    )
                )
            ),
            optional_channels=self._optional_observation_channels,
        )
        ordinal = self._status.requests + 1
        request_id = f"{self._binding.instance}-g{context.generation}-r{ordinal}"
        trace_id = f"model-{self._binding.instance}-g{context.generation}-r{ordinal}"
        created = time.monotonic_ns()
        deadline = created + int(self._required_config().scheduling.inference_timeout_s * 1_000_000_000)
        request = await self._await_sync_external(
            lambda: adapter.build_request(
                view,
                request_id=request_id,
                trace_id=trace_id,
                created_monotonic_ns=created,
                deadline_monotonic_ns=deadline,
            ),
            name=f"fastsim-model-adapter-build-request:{request_id}",
            timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
        )
        self._validate_request(
            request,
            view,
            request_id=request_id,
            trace_id=trace_id,
            created_monotonic_ns=created,
            deadline_monotonic_ns=deadline,
        )
        self._status.requests += 1
        self._status.last_request_id = request.request_id
        self._status.inflight_requests = 1
        started = time.monotonic_ns()
        task = self._create_owned_task(
            transport.infer(request),
            name=f"fastsim-model-infer:{request.request_id}",
        )
        try:
            remaining_s = (request.deadline_monotonic_ns - time.monotonic_ns()) / 1_000_000_000
            if remaining_s <= 0.0:
                await self._cancel_inference_task(task, request.request_id)
                raise TimeoutError("model inference exceeded its canonical deadline")
            done, _ = await asyncio.wait((task,), timeout=remaining_s)
            if task not in done:
                await self._cancel_inference_task(task, request.request_id)
                raise TimeoutError("model inference exceeded its canonical deadline")
            response = task.result()
            received_monotonic_ns = time.monotonic_ns()
            if received_monotonic_ns > request.deadline_monotonic_ns:
                self._status.stale_responses += 1
                raise TimeoutError("model inference response arrived after its canonical deadline")
            validate_response_basis(request, response)
            if response.payload_codec != self._required_response_codec():
                raise ValueError("model response codec differs from the Host-negotiated codec")
            latest, update = await kernel.observe()
            if update.changed or latest.generation != context.generation:
                self._status.stale_responses += 1
                return _GenerationReset(latest, update.token)
            batch = await self._await_sync_external(
                lambda: adapter.decode_response(response, observation=view),
                name=f"fastsim-model-adapter-decode-response:{request.request_id}",
                timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
            )
            batch = replace(
                batch,
                produced_at_monotonic_ns=received_monotonic_ns,
                details={
                    **dict(batch.details),
                    "remote_produced_monotonic_ns": response.produced_monotonic_ns,
                    "transport_received_monotonic_ns": received_monotonic_ns,
                },
            )
            self._validate_batch(batch, view)
            post_decode, post_decode_update = await kernel.observe()
            if post_decode_update.changed or post_decode.generation != context.generation:
                self._status.stale_responses += 1
                return _GenerationReset(post_decode, post_decode_update.token)
            self._status.responses += 1
            self._status.last_observation_id = view.observation_id
            self._status.last_response_id = response.response_id
            self._status.last_response_request_id = response.request_id
            self._status.last_remote_produced_monotonic_ns = response.produced_monotonic_ns
            self._status.last_transport_received_monotonic_ns = received_monotonic_ns
            self._status.last_inference_latency_ms = (received_monotonic_ns - started) / 1_000_000
            return _InferenceCycle(context, generation_token, batch, post_decode)
        finally:
            self._status.inflight_requests = 0
            if not task.done():
                await self._settle_cancelled_task(task, timeout_s=_TRANSPORT_CANCEL_TIMEOUT_S)

    async def _wait_for_observation(
        self,
        context: ControlContext,
        generation_token: GenerationToken,
    ) -> tuple[ControlContext, GenerationToken] | _GenerationReset:
        """Wait for one complete canonical snapshot; never combine ticks or generations."""

        scheduling = self._required_config().scheduling
        deadline = asyncio.get_running_loop().time() + scheduling.observation_timeout_s
        required = self._required_adapter().descriptor.required_observation_channels
        # SDK-style adapters declare a capability ceiling as optional channels,
        # then select their actual required subset in policy.required_channels.
        # Wait for that subset before calling build_request; otherwise the first
        # request can fail while a camera has not published its initial frame.
        selected = self._required_config().policy.config.get("required_channels")
        if isinstance(selected, (tuple, list)) and all(type(key) is str for key in selected):
            required = tuple(dict.fromkeys((*required, *selected)))
        while not self._stop_requested.is_set():
            pending: list[str] = []
            for key in required:
                sample = context.observation.values.get(key)
                if sample is None:
                    pending.append(f"{key}=absent")
                elif sample.freshness is Freshness.ERROR:
                    raise ValueError(f"required model observation provider failed: {key} ({sample.error_code})")
                elif sample.freshness is not Freshness.FRESH or sample.value is None:
                    reason = "empty" if sample.value is None else sample.freshness.value
                    pending.append(f"{key}={reason}")
            if not pending:
                return context, generation_token
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                raise ModelObservationTimeout(f"required model observations not ready: {', '.join(pending)}")
            await asyncio.sleep(min(scheduling.poll_interval_s, remaining))
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                raise ModelObservationTimeout(f"required model observations not ready: {', '.join(pending)}")
            try:
                latest, update = await self._await_external(
                    self._required_kernel().observe(),
                    name=f"fastsim-model-observation:{self._binding.instance}",
                    timeout_s=remaining,
                )
            except TimeoutError:
                if asyncio.get_running_loop().time() >= deadline:
                    raise ModelObservationTimeout(
                        f"required model observations not ready: {', '.join(pending)}"
                    ) from None
                raise
            if asyncio.get_running_loop().time() >= deadline:
                raise ModelObservationTimeout(f"required model observations not ready: {', '.join(pending)}")
            if update.changed or latest.generation != context.generation:
                return _GenerationReset(latest, update.token)
            context, generation_token = latest, update.token
        raise asyncio.CancelledError

    async def _cancel_inference_task(
        self,
        task: asyncio.Task[InferenceResponse],
        request_id: str,
    ) -> None:
        cancel_timeout_s = _TRANSPORT_CANCEL_TIMEOUT_S
        with suppress(asyncio.CancelledError, TimeoutError, Exception):
            await self._await_external(
                self._required_transport().cancel(request_id, cancel_timeout_s),
                name=f"fastsim-model-transport-cancel:{request_id}",
                timeout_s=cancel_timeout_s,
            )
        await self._settle_cancelled_task(task, timeout_s=cancel_timeout_s)

    async def _submit_cycle(
        self,
        cycle: _InferenceCycle,
        *,
        replaced: ExecutionHandle | None,
    ) -> ExecutionHandle:
        kernel = self._required_kernel()
        candidate = lower_intent_batch(
            cycle.batch,
            basis=cycle.basis,
            producer="fastsim.model",
            producer_version=PLUGIN_VERSION,
        )
        chunk = kernel.build(candidate, generation_token=cycle.generation_token)
        self._status.submitted_chunks += 1
        try:
            if replaced is None:
                handle = await kernel.submit(chunk)
            else:
                replacement = await kernel.replace(replaced, chunk)
                predecessor = replacement.replaced_result
                self._record_terminal(predecessor)
                scheduling = self._required_config().scheduling
                valid_preemption = (
                    predecessor.status is ChunkStatus.PREEMPTED
                    and predecessor.applied_frames >= scheduling.trigger_after_applied_frames
                    and predecessor.applied_frames < predecessor.planned_frames
                    and predecessor.planned_frames == scheduling.horizon_frames
                )
                if not valid_preemption:
                    self._status.progress_overruns += 1
                    with suppress(Exception):
                        cancelled = await kernel.cancel(replacement.replacement)
                        self._record_terminal(cancelled)
                    raise ModelProgressOverrun(
                        "receding-horizon predecessor did not preempt at or after the trigger before its horizon"
                    )
                handle = replacement.replacement
        except BaseException:
            self._status.rejected_chunks += 1
            raise
        self._status.admitted_chunks += 1
        self._active = handle
        self._status.active_chunk_id = handle.chunk_id
        return handle

    async def _wait_for_progress_trigger(
        self,
        handle: ExecutionHandle,
        context: ControlContext,
    ) -> _ProgressTrigger | _GenerationReset:
        kernel = self._required_kernel()
        trigger = self._required_config().scheduling.trigger_after_applied_frames
        event_wait = getattr(kernel, "wait_for_applied_frames", None)
        while not self._stop_requested.is_set():
            if callable(event_wait):
                progress = await event_wait(handle, trigger, timeout_s=None)
            else:
                progress = kernel.progress(handle)
            if progress.status in _TERMINAL:
                latest, update = await kernel.observe()
                result = await kernel.wait_terminal(handle)
                self._record_terminal(result)
                if update.changed or latest.generation != context.generation:
                    return _GenerationReset(latest, update.token)
                self._status.progress_overruns += 1
                raise ModelProgressOverrun("model chunk became terminal before a successor could preempt it")
            if progress.applied_frames >= trigger:
                latest, update = await kernel.observe()
                if update.changed or latest.generation != context.generation:
                    return _GenerationReset(latest, update.token)
                return _ProgressTrigger(latest, update.token)
            if callable(event_wait):
                raise RuntimeError("Core progress event returned before its requested threshold")
            await asyncio.sleep(self._required_config().scheduling.poll_interval_s)
        raise asyncio.CancelledError

    async def _cancel_active(self, handle: ExecutionHandle) -> None:
        result = await self._required_kernel().cancel(handle)
        self._record_terminal(result)

    async def _cancel_owned_after_worker_exit(self) -> str | None:
        handle = self._active
        if handle is None:
            return None
        try:
            await self._cancel_active(handle)
        except Exception as error:
            return type(error).__name__
        return None

    async def _stop_kernel_after_cancel_failure(self) -> str | None:
        kernel = self._required_kernel()
        try:
            if kernel.state in {ProducerState.STARTED, ProducerState.STOPPING}:
                await kernel.stop()
        except BaseException as error:
            failure = type(error).__name__
            self._record_cleanup_failures([f"fault_kernel_stop:{failure}"])
            return failure
        self._active = None
        self._status.active_chunk_id = None
        return None

    def _record_terminal(self, result: ChunkResult) -> None:
        self._status.last_terminal_status = result.status.value
        self._status.last_terminal_applied_frames = result.applied_frames
        if result.status is ChunkStatus.PREEMPTED:
            self._status.preempted_chunks += 1
            self._status.last_preempted_chunk_id = result.chunk_id
            self._status.last_preempted_applied_frames = result.applied_frames
            self._status.last_preempted_planned_frames = result.planned_frames
        elif result.status is ChunkStatus.SUCCEEDED:
            self._status.completed_chunks += 1
        else:
            self._status.rejected_chunks += 1
        if self._status.active_chunk_id == result.chunk_id:
            self._status.active_chunk_id = None
        if self._active is not None and self._active.chunk_id == result.chunk_id:
            self._active = None

    async def _reset_adapter(self, context: ControlContext) -> None:
        adapter = self._required_adapter()
        await self._await_sync_external(
            lambda: adapter.reset(run_id=context.run_id, generation=context.generation),
            name=f"fastsim-model-adapter-reset:{self._binding.instance}",
            timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
        )
        self._status.generation = context.generation

    def _validate_request(
        self,
        request: InferenceRequest,
        view: ObservationView,
        *,
        request_id: str,
        trace_id: str,
        created_monotonic_ns: int,
        deadline_monotonic_ns: int,
    ) -> None:
        if not isinstance(request, InferenceRequest):
            raise TypeError("model adapter returned a non-canonical inference request")
        actual = (
            request.request_id,
            request.trace_id,
            request.run_id,
            request.generation,
            request.observation_id,
            request.created_monotonic_ns,
            request.deadline_monotonic_ns,
            request.payload_codec,
        )
        expected = (
            request_id,
            trace_id,
            view.run_id,
            view.generation,
            view.observation_id,
            created_monotonic_ns,
            deadline_monotonic_ns,
            self._required_request_codec(),
        )
        if actual != expected:
            raise ValueError("model adapter request differs from Host-owned identity, deadline, codec, or basis")

    def _validate_batch(self, batch: ControlIntentBatch, view: ObservationView) -> None:
        if not isinstance(batch, ControlIntentBatch):
            raise TypeError("model adapter returned a non-canonical intent batch")
        if (batch.run_id, batch.generation, batch.observation_id) != (
            view.run_id,
            view.generation,
            view.observation_id,
        ):
            raise ValueError("model adapter intent differs from its ObservationView basis")
        horizon = self._required_config().scheduling.horizon_frames
        if any(len(intent.frames) != horizon for intent in batch.intents):
            raise ValueError("model intent horizon differs from the expanded scheduling lock")

    def _limit_reached(self) -> bool:
        maximum = self._required_config().scheduling.max_requests
        return maximum is not None and self._status.responses >= maximum

    def _worker_done(self, task: asyncio.Task[None]) -> None:
        if task.cancelled():
            return
        error = task.exception()
        if error is not None and self._status.last_error_code is None:
            self._status.last_error_code = type(error).__name__

    def _required_config(self) -> ModelHostConfig:
        if self._config is None:
            raise RuntimeError("Model Host is not configured")
        return self._config

    def _required_kernel(self) -> ControlProducerKernel:
        if self._kernel is None:
            raise RuntimeError("Model Host control kernel is unavailable")
        return self._kernel

    def _required_adapter(self) -> ModelSemanticAdapter:
        if self._adapter is None:
            raise RuntimeError("Model Host semantic adapter is unavailable")
        return self._adapter

    def _required_transport(self) -> ModelTransport:
        if self._transport is None:
            raise RuntimeError("Model Host transport is unavailable")
        return self._transport

    def _required_request_codec(self) -> str:
        if self._request_codec is None:
            raise RuntimeError("Model Host request codec is unavailable")
        return self._request_codec

    def _required_response_codec(self) -> str:
        if self._response_codec is None:
            raise RuntimeError("Model Host response codec is unavailable")
        return self._response_codec

    def _create_owned_task(self, awaitable: Awaitable[_T], *, name: str) -> asyncio.Task[_T]:
        task: asyncio.Task[_T] = asyncio.create_task(_consume(awaitable), name=name)
        owned = cast(asyncio.Task[object], task)
        self._owned_tasks.add(owned)
        owned.add_done_callback(self._owned_task_done)
        return task

    def _owned_task_done(self, task: asyncio.Task[object]) -> None:
        was_orphaned = task in self._orphaned_tasks
        self._owned_tasks.discard(task)
        self._orphaned_tasks.discard(task)
        try:
            error = task.exception()
        except asyncio.CancelledError:
            return
        if was_orphaned and isinstance(error, _LateResultDisposalFailed):
            failure = str(error)
            self._record_cleanup_failures([failure])
            if self._status.last_error_code is None:
                self._status.last_error_code = failure

    def _mark_orphaned(self, task: asyncio.Task[object]) -> None:
        if task in self._orphaned_tasks:
            return
        self._orphaned_tasks.add(task)
        self._status.orphaned_tasks_total += 1

    async def _await_external(
        self,
        awaitable: Awaitable[_T],
        *,
        name: str,
        timeout_s: float,
        cancel_on_timeout: bool = True,
    ) -> _T:
        task = self._create_owned_task(awaitable, name=name)
        try:
            done, _ = await asyncio.wait((task,), timeout=timeout_s)
        except BaseException:
            if cancel_on_timeout:
                await self._settle_cancelled_task(task, timeout_s=_TASK_CANCEL_GRACE_S)
            else:
                self._mark_orphaned(cast(asyncio.Task[object], task))
            raise
        if task in done:
            return task.result()
        if cancel_on_timeout:
            await self._settle_cancelled_task(task, timeout_s=_TASK_CANCEL_GRACE_S)
        else:
            self._mark_orphaned(cast(asyncio.Task[object], task))
        raise TimeoutError(f"{name} exceeded its Host-owned deadline")

    async def _settle_cancelled_task(self, task: asyncio.Task[_T], *, timeout_s: float) -> bool:
        owned = cast(asyncio.Task[object], task)
        if task.done():
            return True
        task.cancel()
        try:
            done, _ = await asyncio.wait((task,), timeout=timeout_s)
        except asyncio.CancelledError:
            self._mark_orphaned(owned)
            raise
        if task not in done:
            self._mark_orphaned(owned)
            return False
        return True

    async def _await_sync_external(
        self,
        operation: Callable[[], _T],
        *,
        name: str,
        timeout_s: float,
        late_result_disposer: Callable[[_T], None] | None = None,
    ) -> _T:
        executor = self._sync_executor
        if executor is None:
            raise RuntimeError("Model Host synchronous subcomponent executor is closed")
        if late_result_disposer is None:
            future = asyncio.get_running_loop().run_in_executor(executor, operation)
            return await self._await_external(
                future,
                name=name,
                timeout_s=timeout_s,
                cancel_on_timeout=False,
            )
        decision_lock = threading.Lock()
        state = {"abandoned": False, "result_ready": False}

        def guarded_operation() -> _T:
            value = operation()
            with decision_lock:
                abandoned = state["abandoned"]
                if not abandoned:
                    state["result_ready"] = True
            if abandoned:
                try:
                    late_result_disposer(value)
                except BaseException as error:
                    raise _LateResultDisposalFailed(f"late_result_dispose:{type(error).__name__}") from error
                raise _LateResultDisposed(f"late result for {name} was closed")
            return value

        future = asyncio.get_running_loop().run_in_executor(executor, guarded_operation)
        task = self._create_owned_task(future, name=name)
        done, _ = await asyncio.wait((task,), timeout=timeout_s)
        if task in done or task.done():
            return task.result()
        with decision_lock:
            if state["result_ready"]:
                accept_ready_result = True
            else:
                state["abandoned"] = True
                accept_ready_result = False
        if accept_ready_result:
            return await asyncio.shield(task)
        self._mark_orphaned(cast(asyncio.Task[object], task))
        raise TimeoutError(f"{name} exceeded its Host-owned deadline")

    def _shutdown_sync_executor(self) -> None:
        executor, self._sync_executor = self._sync_executor, None
        if executor is None:
            return
        executor.shutdown(wait=not self._orphaned_tasks, cancel_futures=True)

    async def _close_transport(self) -> None:
        transport = self._transport
        if transport is None:
            return
        await self._close_transport_instance(transport)

    async def _close_transport_instance(self, transport: ModelTransport) -> None:
        await self._await_external(
            transport.close(),
            name=f"fastsim-model-transport-close:{self._binding.instance}",
            timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
        )

    async def _close_adapter_instance(self, adapter: ModelSemanticAdapter) -> None:
        await self._await_sync_external(
            adapter.close,
            name=f"fastsim-model-adapter-close:{self._binding.instance}",
            timeout_s=_TRANSPORT_LIFECYCLE_TIMEOUT_S,
        )

    def _record_cleanup_failures(self, failures: list[str]) -> None:
        if not failures:
            return
        self._status.cleanup_failures = (*self._status.cleanup_failures, *failures)


async def _consume(awaitable: Awaitable[_T]) -> _T:
    return await awaitable


def _dispose_unopened_component(component: object) -> None:
    close = getattr(component, "close", None)
    if not callable(close):
        return
    result = close()
    if inspect.isawaitable(result):
        asyncio.run(_consume(result))


__all__ = ("ModelHostStatus", "ModelObservationTimeout", "ModelPlugin", "ModelProgressOverrun")
