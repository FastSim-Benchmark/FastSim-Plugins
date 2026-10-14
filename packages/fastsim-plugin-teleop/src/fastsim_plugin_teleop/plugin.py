"""Safety-enforcing Teleop Host and canonical control-intent lowering."""

from __future__ import annotations

import asyncio
import inspect
import logging
import math
import threading
import time
from collections import deque
from collections.abc import Awaitable, Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from dataclasses import dataclass, replace
from enum import StrEnum
from typing import Protocol, TypeVar, cast

from fastsim.api import EVENT_PUBLISH_SERVICE_ID, EventPublishService
from fastsim.control import (
    ChunkExecutionPolicy,
    ChunkResult,
    CompletionPolicy,
    ControlContext,
    IdlePolicy,
    IdlePolicyKind,
    PreemptionPolicy,
    TerminalPolicy,
    WorldChangePolicy,
)
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim_control_producer import (
    CandidateFrame,
    ControlCandidate,
    ControlProducerKernel,
    ExecutionHandle,
    ExecutionReplacement,
    GenerationToken,
    GenerationUpdate,
    ProducerKernelOptions,
    ProducerState,
    TrackCandidate,
)
from fastsim_control_source_spi import ControlIntentBatch, ObservationChannel, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame, DevicePose, TeleopDeviceDriver, TeleopDeviceDriverFactory
from fastsim_teleop_mapping_spi import MappingOutputCapability, TeleopMapping, TeleopMappingFactory

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .config import ComponentLock, TeleopHostConfig, parse_config
from .discovery import load_driver_factory, load_mapping_factory

_TASK_CANCEL_GRACE_S = 0.05
_TERMINAL_INPUT_FAULTS = frozenset({"driver_failed", "driver_read_unresponsive"})
_LOGGER = logging.getLogger(__name__)

_T = TypeVar("_T")


class TeleopSafetyState(StrEnum):
    WAIT_NEUTRAL = "wait_neutral"
    DISARMED = "disarmed"
    ARMED = "armed"
    STOPPED = "stopped"
    FAILED = "failed"


@dataclass(frozen=True, slots=True)
class SafetyTransition:
    monotonic_ns: int
    previous: TeleopSafetyState
    current: TeleopSafetyState
    reason: str
    connection_epoch: int | None
    device_sequence: int | None


@dataclass(frozen=True, slots=True)
class TeleopStatus:
    lifecycle: ProducerState
    safety: TeleopSafetyState
    connected: bool
    armed: bool
    connection_epoch: int | None
    last_device_sequence: int | None
    last_source_captured_monotonic_ns: int | None
    last_host_received_monotonic_ns: int | None
    queue_depth: int
    queue_capacity: int
    dropped_frames: int
    rejected_frames: int
    submitted_chunks: int
    replaced_chunks: int
    cancelled_chunks: int
    last_error_code: str | None
    terminal_failure_source: str | None
    terminal_failure_event_published: bool
    transitions: tuple[SafetyTransition, ...]
    active_orphaned_tasks: int
    orphaned_tasks_total: int
    cleanup_failures: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class _InputFault:
    code: str
    error_type: str | None = None


@dataclass(frozen=True, slots=True)
class _ReceivedFrame:
    frame: DeviceFrame
    host_received_monotonic_ns: int


@dataclass(frozen=True, slots=True)
class _DriverReadTimeout:
    error: TimeoutError


class _DriverReadUnresponsive(RuntimeError):
    pass


class _LateResultDisposed(RuntimeError):
    pass


class _LateResultDisposalFailed(RuntimeError):
    pass


class _MappingOperationFailed(RuntimeError):
    def __init__(self, error_type: str) -> None:
        self.error_type = error_type
        super().__init__(f"Teleop Mapping operation failed with {error_type}")


class _ProducerKernelPort(Protocol):
    @property
    def state(self) -> ProducerState: ...

    def prepare(self, context: PluginRuntimeContext) -> None: ...

    async def start(self) -> None: ...

    async def observe(self) -> tuple[ControlContext, GenerationUpdate]: ...

    def build(self, candidate: ControlCandidate, *, generation_token: GenerationToken) -> object: ...

    async def submit(self, chunk: object) -> ExecutionHandle: ...

    async def replace(self, replaced: ExecutionHandle, chunk: object) -> ExecutionReplacement: ...

    async def cancel(self, handle: ExecutionHandle) -> ChunkResult: ...

    async def stop(self) -> None: ...

    async def close(self) -> None: ...


class TeleopPlugin:
    """Own one Driver, one Mapping and one scoped FastSim control session."""

    def __init__(
        self,
        binding: PluginBinding,
        *,
        kernel: _ProducerKernelPort | None = None,
        driver_loader: Callable[[ComponentLock], TeleopDeviceDriverFactory] | None = None,
        mapping_loader: Callable[[ComponentLock], TeleopMappingFactory] | None = None,
    ) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Teleop plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("Teleop plugin binding does not match its component contract")
        config = parse_config(binding.config)
        options = ProducerKernelOptions(
            operation_timeout_s=config.operation_timeout_s,
            cleanup_timeout_s=config.cleanup_timeout_s,
            heartbeat_interval_s=config.heartbeat_interval_s,
            max_inflight=1,
        )
        self._binding = binding
        self._config = config
        self._kernel = (
            cast(_ProducerKernelPort, ControlProducerKernel(binding_instance=binding.instance, options=options))
            if kernel is None
            else kernel
        )
        self._driver_loader = load_driver_factory if driver_loader is None else driver_loader
        self._mapping_loader = load_mapping_factory if mapping_loader is None else mapping_loader
        self._driver: TeleopDeviceDriver | None = None
        self._mapping: TeleopMapping | None = None
        self._events: EventPublishService | None = None
        self._queue: asyncio.Queue[_ReceivedFrame | _InputFault] = asyncio.Queue(maxsize=config.queue_capacity)
        self._tasks: tuple[asyncio.Task[None], ...] = ()
        self._safety = TeleopSafetyState.WAIT_NEUTRAL
        self._transitions: deque[SafetyTransition] = deque(maxlen=128)
        self._connected = False
        self._device_id: str | None = None
        self._connection_epoch: int | None = None
        self._last_sequence: int | None = None
        self._last_source_captured_monotonic_ns: int | None = None
        self._last_host_received_monotonic_ns: int | None = None
        self._sequence_rollback_latched = False
        self._last_deadman: bool | None = None
        self._active: ExecutionHandle | None = None
        self._dropped_frames = 0
        self._rejected_frames = 0
        self._submitted_chunks = 0
        self._replaced_chunks = 0
        self._cancelled_chunks = 0
        self._last_error_code: str | None = None
        self._terminal_failure_source: str | None = None
        self._terminal_failure_event_published = False
        self._stopping = False
        self._owned_tasks: set[asyncio.Task[object]] = set()
        self._orphaned_tasks: set[asyncio.Task[object]] = set()
        self._orphaned_tasks_total = 0
        self._cleanup_failures: tuple[str, ...] = ()
        self._sync_executor: ThreadPoolExecutor | None = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix=f"fastsim-teleop-sync-{binding.instance}",
        )

    @property
    def state(self) -> ProducerState:
        return self._kernel.state

    @property
    def status(self) -> TeleopStatus:
        return TeleopStatus(
            lifecycle=self.state,
            safety=self._safety,
            connected=self._connected,
            armed=self._safety is TeleopSafetyState.ARMED,
            connection_epoch=self._connection_epoch,
            last_device_sequence=self._last_sequence,
            last_source_captured_monotonic_ns=self._last_source_captured_monotonic_ns,
            last_host_received_monotonic_ns=self._last_host_received_monotonic_ns,
            queue_depth=self._queue.qsize(),
            queue_capacity=self._config.queue_capacity,
            dropped_frames=self._dropped_frames,
            rejected_frames=self._rejected_frames,
            submitted_chunks=self._submitted_chunks,
            replaced_chunks=self._replaced_chunks,
            cancelled_chunks=self._cancelled_chunks,
            last_error_code=self._last_error_code,
            terminal_failure_source=self._terminal_failure_source,
            terminal_failure_event_published=self._terminal_failure_event_published,
            transitions=tuple(self._transitions),
            active_orphaned_tasks=len(self._orphaned_tasks),
            orphaned_tasks_total=self._orphaned_tasks_total,
            cleanup_failures=self._cleanup_failures,
        )

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Teleop runtime context differs from the factory binding")
        events = context.services.require("event.publish")
        if not isinstance(events, EventPublishService) or events.service_id != EVENT_PUBLISH_SERVICE_ID:
            raise PluginContractError("event.publish has an incompatible public contract")
        self._events = events
        self._kernel.prepare(context)
        driver: TeleopDeviceDriver | None = None
        mapping: TeleopMapping | None = None
        try:
            driver_factory = self._driver_loader(self._config.device)
            mapping_factory = self._mapping_loader(self._config.mapping)
            driver = await self._await_sync_external(
                lambda: driver_factory.create(self._config.device.config),
                name=f"fastsim-teleop-driver-create:{self._binding.instance}",
                timeout_s=self._config.operation_timeout_s,
                late_result_disposer=_dispose_unopened_component,
            )
            mapping = await self._await_sync_external(
                lambda: mapping_factory.create(self._config.mapping.config),
                name=f"fastsim-teleop-mapping-create:{self._binding.instance}",
                timeout_s=self._config.operation_timeout_s,
                late_result_disposer=_dispose_unopened_component,
            )
            if not isinstance(driver, TeleopDeviceDriver) or not isinstance(mapping, TeleopMapping):
                raise TypeError("Teleop subcomponent factory returned an invalid runtime")
            if driver.descriptor != driver_factory.descriptor or mapping.descriptor != mapping_factory.descriptor:
                raise RuntimeError("Teleop subcomponent runtime descriptor differs from its factory")
            _validate_capabilities(driver, mapping, self._config)
            await self._reset_mapping_instance(mapping)
        except BaseException:
            if driver is not None:
                with suppress(BaseException):
                    await self._close_driver_instance(driver)
            if mapping is not None:
                with suppress(BaseException):
                    await self._close_mapping_instance(mapping)
            with suppress(BaseException):
                await self._kernel.close()
            self._events = None
            self._shutdown_sync_executor()
            raise
        self._driver = driver
        self._mapping = mapping

    async def start(self) -> None:
        driver = self._required_driver()
        self._required_mapping()
        await self._kernel.start()
        try:
            await self._await_external(
                driver.open(),
                name=f"fastsim-teleop-driver-open:{self._binding.instance}",
                timeout_s=self._config.operation_timeout_s,
            )
        except BaseException:
            cleanup_failures: list[str] = []
            try:
                await self._close_driver_instance(driver)
            except BaseException as error:
                cleanup_failures.append(f"driver_close:{type(error).__name__}")
            try:
                await self._kernel.stop()
            except BaseException as error:
                cleanup_failures.append(f"kernel_stop:{type(error).__name__}")
            self._record_cleanup_failures(cleanup_failures)
            raise
        self._stopping = False
        self._tasks = (
            self._create_loop_task(
                self._reader_loop(),
                name=f"fastsim-teleop-reader-{self._binding.instance}",
            ),
            self._create_loop_task(
                self._processor_loop(),
                name=f"fastsim-teleop-host-{self._binding.instance}",
            ),
        )

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Teleop stop reason is invalid")
        if self.state is ProducerState.CLOSED:
            return
        failures: list[str] = []
        self._stopping = True
        pending = await self._stop_loop_tasks()
        if pending:
            failures.append("tasks:TimeoutError")
            self._last_error_code = "task_shutdown_timeout"
        driver = self._driver
        if driver is not None:
            try:
                await self._close_driver_instance(driver)
            except BaseException as error:
                failures.append(f"driver_close:{type(error).__name__}")
        if self._kernel.state in {ProducerState.STARTED, ProducerState.STOPPING}:
            try:
                await self._kernel.stop()
            except BaseException as error:
                failures.append(f"kernel_stop:{type(error).__name__}")
        self._active = None
        self._connected = False
        self._record_cleanup_failures(failures)
        if failures:
            self._transition(TeleopSafetyState.FAILED, "plugin_stop_cleanup_failed", None)
            raise RuntimeError(f"Teleop Host stop cleanup failed: {', '.join(failures)}") from None
        self._transition(TeleopSafetyState.STOPPED, "plugin_stop", None)

    async def close(self) -> None:
        if self.state is ProducerState.CLOSED:
            return
        failures: list[str] = []
        if self.state in {ProducerState.STARTED, ProducerState.STOPPING}:
            try:
                await self.stop(_close_reason())
            except BaseException as error:
                failures.append(f"stop:{type(error).__name__}")
        pending = await self._stop_loop_tasks()
        if pending:
            failures.append("tasks:TimeoutError")
        driver, self._driver = self._driver, None
        if driver is not None:
            try:
                await self._close_driver_instance(driver)
            except BaseException as error:
                failures.append(f"driver_close:{type(error).__name__}")
        mapping, self._mapping = self._mapping, None
        if mapping is not None:
            try:
                await self._close_mapping_instance(mapping)
            except BaseException as error:
                failures.append(f"mapping_close:{type(error).__name__}")
        try:
            await self._kernel.close()
        except BaseException as error:
            failures.append(f"kernel_close:{type(error).__name__}")
        self._shutdown_sync_executor()
        self._events = None
        self._record_cleanup_failures(failures)
        if failures:
            raise RuntimeError(f"Teleop Host close cleanup failed: {', '.join(failures)}") from None

    async def _reader_loop(self) -> None:
        driver = self._required_driver()
        try:
            while not self._stopping:
                try:
                    frame = await self._read_driver_frame(driver)
                except TimeoutError:
                    self._offer(_InputFault("watchdog_expired"))
                    continue
                except _DriverReadUnresponsive:
                    self._offer(_InputFault("driver_read_unresponsive"))
                    return
                self._offer(_ReceivedFrame(frame, time.monotonic_ns()))
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self._offer(_InputFault("driver_failed", type(error).__name__))

    async def _processor_loop(self) -> None:
        item: _ReceivedFrame | _InputFault | None = None
        try:
            while not self._stopping:
                item = await self._queue.get()
                if isinstance(item, _InputFault):
                    await self._handle_fault(item)
                else:
                    await self._handle_frame(item.frame, item.host_received_monotonic_ns)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if isinstance(error, _MappingOperationFailed):
                source = "mapping"
                primary_error = f"mapping_failed:{error.error_type}"
            elif isinstance(item, _InputFault) and item.code in _TERMINAL_INPUT_FAULTS:
                source = "driver"
                primary_error = item.code if item.error_type is None else f"{item.code}:{item.error_type}"
            else:
                source = "host"
                primary_error = self._last_error_code or f"host_failed:{type(error).__name__}"
            await self._fail_background(source=source, error_code=primary_error)

    def _offer(self, item: DeviceFrame | _ReceivedFrame | _InputFault) -> None:
        if isinstance(item, DeviceFrame):
            item = _ReceivedFrame(item, time.monotonic_ns())
        try:
            self._queue.put_nowait(item)
            return
        except asyncio.QueueFull:
            pass
        pending: list[_ReceivedFrame | _InputFault] = [item]
        while True:
            try:
                pending.append(self._queue.get_nowait())
            except asyncio.QueueEmpty:
                break
        self._dropped_frames += sum(isinstance(value, _ReceivedFrame) for value in pending)
        terminal = next(
            (value for value in pending if isinstance(value, _InputFault) and value.code in _TERMINAL_INPUT_FAULTS),
            None,
        )
        self._queue.put_nowait(_InputFault("queue_overflow") if terminal is None else terminal)

    async def _handle_fault(self, fault: _InputFault) -> None:
        error_code = fault.code if fault.error_type is None else f"{fault.code}:{fault.error_type}"
        self._last_error_code = error_code
        self._connected = False
        await self._enter_wait_neutral(fault.code, None)
        if fault.code in _TERMINAL_INPUT_FAULTS:
            self._record_terminal_failure(source="driver", error_code=error_code, reason=fault.code)

    async def _handle_frame(self, frame: DeviceFrame, host_received_monotonic_ns: int) -> None:
        now_ns = time.monotonic_ns()
        self._last_source_captured_monotonic_ns = frame.captured_monotonic_ns
        self._last_host_received_monotonic_ns = host_received_monotonic_ns
        if now_ns - host_received_monotonic_ns > int(self._config.watchdog_s * 1_000_000_000):
            self._connected = False
            await self._reject_to_wait("stale_host_queue_frame", frame)
            return
        if self._device_id is None:
            self._device_id = frame.device_id
            self._connection_epoch = frame.connection_epoch
            self._last_sequence = frame.sequence
            self._connected = frame.connected
            await self._enter_wait_neutral("initial_connect" if frame.connected else "initial_disconnect", frame)
            return
        if frame.device_id != self._device_id:
            await self._reject_to_wait("device_identity_changed", frame)
            return
        assert self._connection_epoch is not None
        assert self._last_sequence is not None
        if frame.connection_epoch < self._connection_epoch:
            self._sequence_rollback_latched = True
            await self._reject_to_wait("connection_epoch_rollback", frame)
            return
        if frame.connection_epoch > self._connection_epoch:
            self._connection_epoch = frame.connection_epoch
            self._last_sequence = frame.sequence
            self._sequence_rollback_latched = False
            self._connected = frame.connected
            self._last_deadman = None
            await self._enter_wait_neutral("reconnect", frame)
            return
        if frame.sequence <= self._last_sequence:
            self._connected = frame.connected
            self._last_deadman = None
            self._sequence_rollback_latched = True
            await self._reject_to_wait("sequence_rollback", frame)
            return
        if self._sequence_rollback_latched:
            await self._reject_to_wait("sequence_rollback_latched", frame)
            return
        self._last_sequence = frame.sequence
        if not frame.connected:
            self._connected = False
            self._last_deadman = None
            await self._enter_wait_neutral("disconnect", frame)
            return
        if not self._connected:
            self._connected = True
            self._last_deadman = None
            await self._enter_wait_neutral("input_resumed", frame)
            return
        if not _valid_live_signals(frame, self._required_driver()):
            await self._reject_to_wait("signal_contract_mismatch", frame)
            return
        deadman = frame.buttons[self._config.deadman_signal]
        if self._safety is TeleopSafetyState.WAIT_NEUTRAL:
            if _neutral(frame, self._config.neutral_epsilon, self._config.deadman_signal):
                await self._reset_mapping_instance(self._required_mapping())
                self._last_deadman = False
                self._transition(TeleopSafetyState.DISARMED, "neutral_observed", frame)
            else:
                self._rejected_frames += 1
                if self._rejected_frames % 128 == 0 and _LOGGER.isEnabledFor(logging.DEBUG):
                    _LOGGER.debug(
                        "teleop wait_neutral rejected=%s deadman=%s max_abs_axis=%s axis_units=raw "
                        "epsilon=%s seq=%s device=%s epoch=%s",
                        self._rejected_frames,
                        deadman,
                        max((abs(value) for value in frame.axes.values()), default=0.0),
                        self._config.neutral_epsilon,
                        frame.sequence,
                        frame.device_id,
                        frame.connection_epoch,
                    )
            return
        if self._safety is TeleopSafetyState.DISARMED:
            if not deadman:
                self._last_deadman = False
                return
            if self._last_deadman is not False:
                self._rejected_frames += 1
                return
            self._last_deadman = True
            self._transition(TeleopSafetyState.ARMED, "fresh_deadman_edge", frame)
        elif self._safety is TeleopSafetyState.ARMED:
            if not deadman:
                await self._cancel_active()
                self._last_deadman = False
                self._transition(TeleopSafetyState.DISARMED, "deadman_released", frame)
                return
        else:
            self._rejected_frames += 1
            return
        await self._map_and_submit(frame)

    async def _map_and_submit(self, frame: DeviceFrame) -> None:
        if not frame.buttons[self._config.deadman_signal] or self._safety is not TeleopSafetyState.ARMED:
            self._rejected_frames += 1
            return
        context, update = await self._kernel.observe()
        if update.changed:
            await self._enter_wait_neutral("generation_changed", frame)
            return
        mapping = self._required_mapping()
        observation = _observation_view(context, mapping.descriptor.observation_channels)
        try:
            batch = await self._await_sync_external(
                lambda: mapping.map_frame(frame, observation),
                name=f"fastsim-teleop-mapping-map:{self._binding.instance}",
                timeout_s=self._config.operation_timeout_s,
            )
        except asyncio.CancelledError:
            raise
        except Exception as error:
            raise _MappingOperationFailed(type(error).__name__) from error
        _, after_mapping = await self._kernel.observe()
        if after_mapping.changed:
            await self._enter_wait_neutral("generation_changed_after_mapping", frame)
            return
        if batch is None:
            return
        if not isinstance(batch, ControlIntentBatch):
            raise _MappingOperationFailed("TypeError")
        received_monotonic_ns = time.monotonic_ns()
        batch = replace(
            batch,
            produced_at_monotonic_ns=received_monotonic_ns,
            details={
                **dict(batch.details),
                "source_produced_monotonic_ns": batch.produced_at_monotonic_ns,
                "host_received_monotonic_ns": received_monotonic_ns,
            },
        )
        if not frame.buttons[self._config.deadman_signal] or self._safety is not TeleopSafetyState.ARMED:
            self._rejected_frames += 1
            return
        try:
            _validate_batch(batch, context, mapping)
        except Exception as error:
            raise _MappingOperationFailed(type(error).__name__) from error
        candidate = _candidate(batch, context)
        chunk = self._kernel.build(candidate, generation_token=update.token)
        if self._active is None:
            self._active = await self._kernel.submit(chunk)
            self._submitted_chunks += 1
        else:
            replacement = await self._kernel.replace(self._active, chunk)
            self._active = replacement.replacement
            self._replaced_chunks += 1

    async def _fail_background(self, *, source: str, error_code: str) -> None:
        self._connected = False
        try:
            await self._cancel_active()
        except Exception as cancel_error:
            error_code += f";cancel_failed:{type(cancel_error).__name__}"
            try:
                await self._kernel.stop()
            except BaseException as stop_error:
                error_code += f";kernel_stop_failed:{type(stop_error).__name__}"
                self._record_cleanup_failures([f"fault_kernel_stop:{type(stop_error).__name__}"])
            else:
                self._active = None
        self._record_terminal_failure(source=source, error_code=error_code, reason=f"{source}_terminal_failure")

    def _record_terminal_failure(self, *, source: str, error_code: str, reason: str) -> None:
        self._last_error_code = error_code
        self._terminal_failure_source = source
        self._transition(TeleopSafetyState.FAILED, reason, None)
        self._stopping = True
        publisher = self._events
        if publisher is None or self._terminal_failure_event_published:
            return
        try:
            publisher.publish(
                "teleop.terminal_failure",
                {
                    "error_code": error_code,
                    "run_termination_supported": False,
                    "safety": TeleopSafetyState.FAILED.value,
                    "source": source,
                },
            )
        except Exception as error:
            self._record_cleanup_failures([f"event_publish:{type(error).__name__}"])
        else:
            self._terminal_failure_event_published = True

    async def _reject_to_wait(self, reason: str, frame: DeviceFrame) -> None:
        self._rejected_frames += 1
        await self._enter_wait_neutral(reason, frame)

    async def _enter_wait_neutral(self, reason: str, frame: DeviceFrame | None) -> None:
        await self._cancel_active()
        self._last_deadman = None
        if self._mapping is not None:
            await self._reset_mapping_instance(self._mapping)
        self._transition(TeleopSafetyState.WAIT_NEUTRAL, reason, frame)

    async def _cancel_active(self) -> None:
        handle = self._active
        if handle is None:
            return
        await self._kernel.cancel(handle)
        self._active = None
        self._cancelled_chunks += 1

    def _transition(self, state: TeleopSafetyState, reason: str, frame: DeviceFrame | None) -> None:
        previous = self._safety
        if previous is state and self._transitions and self._transitions[-1].reason == reason:
            return
        self._safety = state
        _LOGGER.debug(
            "teleop transition previous=%s state=%s reason=%s seq=%s device=%s epoch=%s",
            previous.value,
            state.value,
            reason,
            self._last_sequence if frame is None else frame.sequence,
            self._device_id if frame is None else frame.device_id,
            self._connection_epoch if frame is None else frame.connection_epoch,
        )
        self._transitions.append(
            SafetyTransition(
                monotonic_ns=time.monotonic_ns(),
                previous=previous,
                current=state,
                reason=reason,
                connection_epoch=self._connection_epoch if frame is None else frame.connection_epoch,
                device_sequence=self._last_sequence if frame is None else frame.sequence,
            )
        )

    def _required_driver(self) -> TeleopDeviceDriver:
        if self._driver is None:
            raise RuntimeError("Teleop driver is unavailable before prepare")
        return self._driver

    def _required_mapping(self) -> TeleopMapping:
        if self._mapping is None:
            raise RuntimeError("Teleop mapping is unavailable before prepare")
        return self._mapping

    def _create_loop_task(self, awaitable: Awaitable[None], *, name: str) -> asyncio.Task[None]:
        task: asyncio.Task[None] = asyncio.create_task(_consume(awaitable), name=name)
        task.add_done_callback(self._loop_task_done)
        return task

    def _loop_task_done(self, task: asyncio.Task[None]) -> None:
        owned = cast(asyncio.Task[object], task)
        self._orphaned_tasks.discard(owned)
        self._tasks = tuple(item for item in self._tasks if item is not task)
        with suppress(asyncio.CancelledError, Exception):
            task.exception()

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
            if self._last_error_code is None:
                self._last_error_code = failure

    def _mark_orphaned(self, task: asyncio.Task[object]) -> None:
        if task in self._orphaned_tasks:
            return
        self._orphaned_tasks.add(task)
        self._orphaned_tasks_total += 1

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
            raise RuntimeError("Teleop Host synchronous subcomponent executor is closed")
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

    async def _read_driver_frame(self, driver: TeleopDeviceDriver) -> DeviceFrame:
        timeout_s = self._config.watchdog_s
        outer_grace_s = min(0.05, max(0.005, timeout_s * 0.25))

        async def read_result() -> DeviceFrame | _DriverReadTimeout:
            try:
                return await driver.read_frame(timeout_s)
            except TimeoutError as error:
                # Expected absence of input is a normal child-task result. The
                # parent reader owns watchdog handling; task supervisors must
                # not observe this deadline as a failed background operation.
                return _DriverReadTimeout(error)

        task = self._create_owned_task(
            read_result(),
            name=f"fastsim-teleop-driver-read:{self._binding.instance}",
        )
        try:
            done, _ = await asyncio.wait((task,), timeout=timeout_s + outer_grace_s)
        except BaseException:
            await self._settle_cancelled_task(task, timeout_s=_TASK_CANCEL_GRACE_S)
            raise
        if task in done:
            result = task.result()
            if isinstance(result, _DriverReadTimeout):
                raise result.error
            return result
        if not await self._settle_cancelled_task(task, timeout_s=_TASK_CANCEL_GRACE_S):
            raise _DriverReadUnresponsive("Teleop Driver ignored read timeout and cancellation")
        raise TimeoutError("Teleop Driver exceeded its Host-owned read deadline")

    async def _stop_loop_tasks(self) -> tuple[asyncio.Task[None], ...]:
        tasks = tuple(self._tasks)
        if not tasks:
            return ()
        for task in tasks:
            if not task.done():
                task.cancel()
        done, pending = await asyncio.wait(tasks, timeout=self._config.task_shutdown_timeout_s)
        for task in done:
            with suppress(asyncio.CancelledError, Exception):
                task.exception()
        pending_tuple = tuple(pending)
        for task in pending_tuple:
            self._mark_orphaned(cast(asyncio.Task[object], task))
        self._tasks = pending_tuple
        return pending_tuple

    async def _close_driver_instance(self, driver: TeleopDeviceDriver) -> None:
        await self._await_external(
            driver.close(),
            name=f"fastsim-teleop-driver-close:{self._binding.instance}",
            timeout_s=self._config.cleanup_timeout_s,
        )

    async def _reset_mapping_instance(self, mapping: TeleopMapping) -> None:
        await self._await_sync_external(
            mapping.reset,
            name=f"fastsim-teleop-mapping-reset:{self._binding.instance}",
            timeout_s=self._config.operation_timeout_s,
        )

    async def _close_mapping_instance(self, mapping: TeleopMapping) -> None:
        await self._await_sync_external(
            mapping.close,
            name=f"fastsim-teleop-mapping-close:{self._binding.instance}",
            timeout_s=self._config.cleanup_timeout_s,
        )

    def _shutdown_sync_executor(self) -> None:
        executor, self._sync_executor = self._sync_executor, None
        if executor is None:
            return
        executor.shutdown(wait=not self._orphaned_tasks, cancel_futures=True)

    def _record_cleanup_failures(self, failures: list[str]) -> None:
        if failures:
            self._cleanup_failures = (*self._cleanup_failures, *failures)


def _validate_capabilities(driver: TeleopDeviceDriver, mapping: TeleopMapping, config: TeleopHostConfig) -> None:
    capabilities = driver.descriptor.capabilities
    descriptor = mapping.descriptor
    if not set(descriptor.required_axes).issubset(capabilities.axes):
        raise RuntimeError("Teleop Mapping requires axes absent from the selected Driver")
    if not set(descriptor.required_buttons).issubset(capabilities.buttons):
        raise RuntimeError("Teleop Mapping requires buttons absent from the selected Driver")
    if not set(descriptor.required_poses).issubset(capabilities.poses):
        raise RuntimeError("Teleop Mapping requires poses absent from the selected Driver")
    if config.deadman_signal not in capabilities.buttons:
        raise RuntimeError("Teleop deadman signal is absent from the selected Driver")
    if not set(descriptor.observation_channels).issubset(config.observation_channels):
        raise RuntimeError("Teleop Mapping requires observations outside the expanded Host authorization")


def _valid_live_signals(frame: DeviceFrame, driver: TeleopDeviceDriver) -> bool:
    capabilities = driver.descriptor.capabilities
    return (
        set(frame.axes) == set(capabilities.axes)
        and set(frame.buttons) == set(capabilities.buttons)
        and set(frame.poses) == set(capabilities.poses)
    )


def _neutral(frame: DeviceFrame, epsilon: float, deadman_signal: str) -> bool:
    if frame.buttons[deadman_signal] or any(abs(value) > epsilon for value in frame.axes.values()):
        return False
    return all(_neutral_pose(pose, epsilon) for pose in frame.poses.values())


def _neutral_pose(pose: DevicePose, epsilon: float) -> bool:
    if any(abs(value) > epsilon for value in pose.position_xyz_m):
        return False
    x, y, z, w = pose.orientation_xyzw
    return math.sqrt(x * x + y * y + z * z) <= epsilon and abs(abs(w) - 1.0) <= epsilon


def _observation_view(context: ControlContext, channels: tuple[str, ...]) -> ObservationView:
    projected: dict[str, ObservationChannel] = {}
    for key in channels:
        try:
            sample = context.observation.values[key]
        except KeyError:
            raise RuntimeError(f"required Teleop observation channel {key!r} is absent") from None
        projected[key] = ObservationChannel(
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
    snapshot = context.observation
    return ObservationView(
        run_id=context.run_id,
        generation=context.generation,
        sim_tick=snapshot.sim_tick,
        sim_time_s=snapshot.sim_time_s,
        sequence=snapshot.sequence,
        captured_monotonic_ns=snapshot.captured_monotonic_ns,
        observation_id=context.observation_ref.observation_id,
        channels=projected,
    )


def _validate_batch(batch: ControlIntentBatch, context: ControlContext, mapping: TeleopMapping) -> None:
    if (batch.run_id, batch.generation, batch.observation_id) != (
        context.run_id,
        context.generation,
        context.observation_ref.observation_id,
    ):
        raise RuntimeError("Teleop intent batch basis differs from its canonical observation")
    outputs = set(mapping.descriptor.outputs)
    for intent in batch.intents:
        output = MappingOutputCapability(
            intent.binding_role,
            intent.resource_group,
            intent.controller_id,
            intent.command_space_id,
        )
        if output not in outputs:
            raise RuntimeError("Teleop Mapping emitted an undeclared control capability")
    executions = {intent.execution for intent in batch.intents}
    if len(executions) != 1:
        raise RuntimeError("one Teleop intent batch cannot mix execution policies")


def _candidate(batch: ControlIntentBatch, context: ControlContext) -> ControlCandidate:
    hints = batch.intents[0].execution
    execution = ChunkExecutionPolicy(
        completion=CompletionPolicy(hints.completion),
        world_change=WorldChangePolicy(hints.world_change),
        preemption=PreemptionPolicy(hints.preemption),
        terminal=TerminalPolicy(hints.terminal),
        idle=IdlePolicy(
            IdlePolicyKind(hints.idle),
            continue_valid_for_sim_s=hints.continue_valid_for_sim_s,
        ),
        duration_s=hints.duration_s,
    )
    tracks = tuple(
        TrackCandidate(
            track_id=intent.intent_id,
            binding_role=intent.binding_role,
            resource_group=intent.resource_group,
            controller_id=intent.controller_id,
            command_space_id=intent.command_space_id,
            frames=tuple(
                CandidateFrame(frame.time_from_start_s, frame.values, frame.units, frame.frame)
                for frame in intent.frames
            ),
            interpolation=intent.interpolation,
            semantics=intent.semantics,
        )
        for intent in batch.intents
    )
    return ControlCandidate(
        candidate_id=batch.batch_id,
        basis=context,
        tracks=tracks,
        producer=PLUGIN_ID,
        producer_version=PLUGIN_VERSION,
        produced_at_monotonic_ns=batch.produced_at_monotonic_ns,
        execution=execution,
        details=batch.details,
    )


def _close_reason() -> PluginStopReason:
    return PluginStopReason.RUNTIME_STOPPED


async def _consume(awaitable: Awaitable[_T]) -> _T:
    return await awaitable


def _dispose_unopened_component(component: object) -> None:
    close = getattr(component, "close", None)
    if not callable(close):
        return
    result = close()
    if inspect.isawaitable(result):
        asyncio.run(_consume(result))


__all__ = (
    "SafetyTransition",
    "TeleopPlugin",
    "TeleopSafetyState",
    "TeleopStatus",
)
