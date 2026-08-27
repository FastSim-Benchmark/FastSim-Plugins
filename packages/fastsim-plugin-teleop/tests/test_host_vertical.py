from __future__ import annotations

import asyncio
import os
import threading
import time
from collections.abc import Mapping
from dataclasses import replace
from typing import Any

import pytest
from fastsim.api import (
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
)
from fastsim.control import ChunkResult, ChunkStatus, ControlContext, TrackResult, WorldDependencyStamp
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim.runtime import (
    EntityId,
    Freshness,
    ObservationKey,
    ObservationSample,
    ObservationSnapshot,
    WorldStateSnapshot,
)
from fastsim_control_producer import (
    ControlChunkBuilder,
    ExecutionHandle,
    ExecutionReplacement,
    GenerationFence,
    GenerationToken,
    GenerationUpdate,
    ProducerLifecycle,
    ProducerState,
)
from fastsim_control_source_spi import ControlIntentBatch, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame, DriverHealth
from fastsim_teleop_virtual_reference import driver_factory, mapping_factory

import fastsim_plugin_teleop.plugin as teleop_plugin_module
from fastsim_plugin_teleop import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_teleop.plugin import TeleopPlugin, TeleopSafetyState

_AXES = tuple(f"panda_joint{index}" for index in range(1, 8))


class _TargetService:
    service_id = "fastsim.control.targets@1"

    def __init__(self) -> None:
        command = ControlCommandSpaceDescriptor(
            command_space_id="joint.position@1",
            controller_ids=("joint.passthrough@1",),
            axes=tuple(ControlAxisDescriptor(axis, ("rad",)) for axis in _AXES),
            frame_requirement="forbidden",
            allowed_frames=None,
            default_frame=None,
            required_semantics={},
            unit_rule="exact",
            supports_linear=True,
        )
        self._target = ControlTargetDescriptor(
            binding_role="robot",
            entity_id="robots.droid",
            resource_group="arm",
            controller_ids=("joint.passthrough@1",),
            controller_executions=(ControlControllerExecutionDescriptor("joint.passthrough@1", ("hold",), False),),
            command_space_ids=("joint.position@1",),
            command_spaces=(command,),
            max_command_rate_hz=100.0,
        )

    @property
    def descriptors(self) -> tuple[ControlTargetDescriptor, ...]:
        return (self._target,)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        if (binding_role, resource_group) != ("robot", "arm"):
            raise KeyError((binding_role, resource_group))
        return self._target


class _CanonicalKernel:
    """Controlled Producer-Kit seam; Host still builds a canonical ControlChunk."""

    def __init__(self) -> None:
        self.lifecycle = ProducerLifecycle()
        self.fence = GenerationFence()
        self.builder = ControlChunkBuilder(_TargetService())
        self.sequence = 0
        self.chunks: list[object] = []
        self.cancelled: list[str] = []

    @property
    def state(self) -> ProducerState:
        return self.lifecycle.snapshot.state

    def prepare(self, context: PluginRuntimeContext) -> None:
        assert context.run_id == "run-teleop"
        self.lifecycle.prepared()

    async def start(self) -> None:
        self.lifecycle.started()

    async def observe(self) -> tuple[ControlContext, GenerationUpdate]:
        self.sequence += 1
        context = _context(self.sequence)
        return context, self.fence.update(context)

    def build(self, candidate: object, *, generation_token: GenerationToken) -> object:
        self.fence.require_current(generation_token)
        return self.builder.build(candidate, session_id="teleop-session")  # type: ignore[arg-type]

    async def submit(self, chunk: object) -> ExecutionHandle:
        self.chunks.append(chunk)
        value = _chunk(chunk)
        return ExecutionHandle(value.chunk_id, value.session_id, tuple(value.resources))

    async def replace(self, replaced: ExecutionHandle, chunk: object) -> ExecutionReplacement:
        self.chunks.append(chunk)
        value = _chunk(chunk)
        replacement = ExecutionHandle(value.chunk_id, value.session_id, tuple(value.resources))
        return ExecutionReplacement(replaced, replacement, _result(replaced, ChunkStatus.PREEMPTED))

    async def cancel(self, handle: ExecutionHandle) -> ChunkResult:
        self.cancelled.append(handle.chunk_id)
        return _result(handle, ChunkStatus.CANCELLED)

    async def stop(self) -> None:
        self.lifecycle.stopping()
        self.lifecycle.stopped()

    async def close(self) -> None:
        self.lifecycle.closed()


class _GenerationChangeKernel(_CanonicalKernel):
    async def observe(self) -> tuple[ControlContext, GenerationUpdate]:
        self.sequence += 1
        generation = 1 if self.sequence == 1 else 2
        context = _context(self.sequence, generation=generation)
        return context, self.fence.update(context)


class _EventPublisher:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.events: list[tuple[str, Mapping[str, object]]] = []

    def publish(self, topic: str, payload: Mapping[str, object] | None = None) -> object:
        self.events.append((topic, {} if payload is None else dict(payload)))
        return object()


class _PeerClockMapping:
    def __init__(self, config: object) -> None:
        assert isinstance(config, dict)
        self._delegate = mapping_factory().create(config)

    @property
    def descriptor(self):
        return self._delegate.descriptor

    def reset(self) -> None:
        self._delegate.reset()

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None:
        batch = self._delegate.map_frame(frame, observation)
        if batch is None:
            return None
        return replace(
            batch,
            produced_at_monotonic_ns=1,
            details={
                **dict(batch.details),
                "source_produced_monotonic_ns": -1,
                "host_received_monotonic_ns": -1,
            },
        )

    def close(self) -> None:
        self._delegate.close()


class _PeerClockMappingFactory:
    @property
    def descriptor(self):
        return mapping_factory().descriptor

    def create(self, config):
        return _PeerClockMapping(dict(config))


class _CancellationResistantDriver:
    def __init__(self) -> None:
        self.release = asyncio.Event()

    @property
    def descriptor(self):
        return driver_factory().descriptor

    @property
    def health(self) -> DriverHealth:
        return DriverHealth("virtual.1", True, 1, None, 0, 0)

    async def open(self) -> None:
        return None

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        del timeout_s
        while not self.release.is_set():
            try:
                await self.release.wait()
            except asyncio.CancelledError:
                continue
        raise TimeoutError("released cancellation-resistant Driver")

    async def close(self) -> None:
        return None


class _CancellationResistantDriverFactory:
    def __init__(self, driver: _CancellationResistantDriver) -> None:
        self._driver = driver

    @property
    def descriptor(self):
        return self._driver.descriptor

    def create(self, config):
        del config
        return self._driver


class _FailingDriver:
    @property
    def descriptor(self):
        return driver_factory().descriptor

    @property
    def health(self) -> DriverHealth:
        return DriverHealth("virtual.1", True, 1, None, 0, 0)

    async def open(self) -> None:
        return None

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        del timeout_s
        raise RuntimeError("injected Driver failure")

    async def close(self) -> None:
        return None


class _FailingDriverFactory:
    @property
    def descriptor(self):
        return driver_factory().descriptor

    def create(self, config):
        del config
        return _FailingDriver()


class _PeerClockDriver:
    def __init__(self, config: dict[str, object]) -> None:
        self._delegate = driver_factory().create(config)

    @property
    def descriptor(self):
        return self._delegate.descriptor

    @property
    def health(self) -> DriverHealth:
        return self._delegate.health

    async def open(self) -> None:
        await self._delegate.open()

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        frame = await self._delegate.read_frame(timeout_s)
        # This timestamp belongs to an unrelated peer clock and is therefore
        # deliberately incomparable with the Host monotonic clock.
        return replace(frame, captured_monotonic_ns=frame.sequence)

    async def close(self) -> None:
        await self._delegate.close()


class _PeerClockDriverFactory:
    @property
    def descriptor(self):
        return driver_factory().descriptor

    def create(self, config):
        return _PeerClockDriver(dict(config))


class _CancelFailKernel(_CanonicalKernel):
    def __init__(self) -> None:
        super().__init__()
        self.cancel_calls = 0
        self.stop_calls = 0

    async def cancel(self, handle: ExecutionHandle) -> ChunkResult:
        del handle
        self.cancel_calls += 1
        raise RuntimeError("injected cancel failure")

    async def stop(self) -> None:
        self.stop_calls += 1
        await super().stop()


class _BlockingMapping:
    def __init__(self, config: dict[str, object], release: threading.Event) -> None:
        self._delegate = mapping_factory().create(config)
        self._release = release

    @property
    def descriptor(self):
        return self._delegate.descriptor

    def reset(self) -> None:
        self._delegate.reset()

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None:
        self._release.wait()
        return self._delegate.map_frame(frame, observation)

    def close(self) -> None:
        self._delegate.close()


class _BlockingMappingFactory:
    def __init__(self, release: threading.Event) -> None:
        self._release = release

    @property
    def descriptor(self):
        return mapping_factory().descriptor

    def create(self, config):
        return _BlockingMapping(dict(config), self._release)


class _LateAsyncClosable:
    def __init__(self) -> None:
        self.closed = threading.Event()

    async def close(self) -> None:
        self.closed.set()


class _LateAsyncCloseFailure:
    async def close(self) -> None:
        raise RuntimeError("injected late async close failure")


def _chunk(value: object) -> Any:
    assert type(value).__name__ == "ControlChunk"
    return value


def _result(handle: ExecutionHandle, status: ChunkStatus) -> ChunkResult:
    return ChunkResult(
        chunk_id=handle.chunk_id,
        session_id=handle.session_id,
        status=status,
        accepted_sequence=1,
        accepted_tick=1,
        started_tick=1,
        finished_tick=1,
        planned_frames=2,
        applied_batches=0,
        applied_frames=0,
        track_results=(TrackResult("arm", 2, 0, 0, None),),
        final_observation=None,
        reason_code="test_terminal",
    )


def _context(sequence: int, *, generation: int = 1) -> ControlContext:
    captured = time.monotonic_ns()
    tick = sequence
    sim_time = sequence / 100.0
    sample = ObservationSample(
        key=ObservationKey("robot.joint_position"),
        entity_id=EntityId("robots.droid"),
        value=tuple(0.01 * index for index in range(13)),
        schema="robot.joint-position@1",
        schema_version="1",
        shape=(13,),
        dtype="float64",
        frame="none",
        unit="rad",
        provider="unirobosim.isaaclab",
        provider_version="1.0.0",
        run_id="run-teleop",
        generation=generation,
        sim_tick=tick,
        sim_time_s=sim_time,
        sequence=sequence,
        captured_monotonic_ns=captured,
        provenance={},
        freshness=Freshness.FRESH,
    )
    observation = ObservationSnapshot(
        "run-teleop",
        generation,
        tick,
        sim_time,
        sequence,
        captured,
        "fastsim-observation/1",
        {"robot.joint_position": sample},
    )
    world = WorldStateSnapshot(
        "run-teleop",
        generation,
        tick,
        sim_time,
        sequence,
        captured,
        "fastsim-world-state/1",
        {},
    )
    return ControlContext(
        "run-teleop",
        generation,
        world,
        observation,
        WorldDependencyStamp(generation, "scene-1", "collision-1"),
        ("robot.joint_position",),
    )


def _pose(x: float = 0.0) -> dict[str, object]:
    return {
        "frame": "device",
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "position_xyz_m": [x, 0.0, 0.0],
    }


def _frame(
    sequence: int,
    *,
    epoch: int = 1,
    deadman: bool = False,
    axis: float = 0.0,
    pose_x: float = 0.0,
    connected: bool = True,
    delay_s: float = 0.001,
) -> dict[str, object]:
    signals: dict[str, object]
    if connected:
        signals = {
            "axes": {"axis.joint1": axis},
            "buttons": {"button.deadman": deadman},
            "poses": {"pose.hand": _pose(pose_x)},
        }
    else:
        signals = {"axes": {}, "buttons": {}, "poses": {}}
    return {
        **signals,
        "connected": connected,
        "connection_epoch": epoch,
        "connection_quality": 1.0 if connected else 0.0,
        "delay_s": delay_s,
        "sequence": sequence,
    }


def _script() -> list[dict[str, object]]:
    return [
        _frame(1),
        _frame(2),
        _frame(3, deadman=True, axis=0.2),
        _frame(4, deadman=True, pose_x=0.1),
        _frame(5, deadman=False),
        _frame(6, deadman=True, axis=-0.2),
        _frame(7, deadman=True, axis=0.3, delay_s=0.04),
        _frame(8),
        _frame(9, deadman=True, pose_x=-0.1),
        _frame(10, connected=False),
        _frame(1, epoch=2, deadman=True, axis=0.5),
        _frame(2, epoch=2),
        _frame(3, epoch=2, deadman=True, axis=0.1),
        _frame(2, epoch=2, deadman=True, axis=0.1),
        _frame(4, epoch=2),
        _frame(1, epoch=3, deadman=True, axis=0.7),
        _frame(2, epoch=3),
        _frame(3, epoch=3, deadman=True, axis=-0.4),
    ]


def _config(
    frames: list[dict[str, object]],
    *,
    queue_capacity: int = 32,
    operation_timeout_s: float = 1.0,
) -> dict[str, object]:
    driver = driver_factory().descriptor
    mapping = mapping_factory().descriptor
    return {
        "device": _component_lock(
            driver,
            "fastsim.teleop_drivers",
            {"device_id": "virtual.1", "frames": frames, "queue_capacity": len(frames)},
        ),
        "mapping": _component_lock(
            mapping,
            "fastsim.teleop_mappings",
            {
                "axis_scale": 0.25,
                "hold_s": 0.1,
                "joint_indices": [0, 1, 2, 3, 4, 5, 6],
                "pose_scale": 0.5,
            },
        ),
        "deadman": {"signal": "button.deadman", "watchdog_ms": 20.0, "neutral_epsilon": 0.001},
        "observations": {"mode": "explicit", "channels": {"joint_state": "robot.joint_position"}},
        "queues": {"device_frames": queue_capacity},
        "runtime": {
            "operation_timeout_s": operation_timeout_s,
            "cleanup_timeout_s": 1.0,
            "heartbeat_interval_s": 0.1,
            "task_shutdown_timeout_s": 1.0,
        },
    }


def _component_lock(descriptor: object, entry_point_group: str, config: dict[str, object]) -> dict[str, object]:
    return {
        "schema": "fastsim-config-component-lock/1",
        "identity": descriptor.component_id,  # type: ignore[attr-defined]
        "version": descriptor.component_version,  # type: ignore[attr-defined]
        "variant": "*",
        "manifest_sha256": "c" * 64,
        "api_version": descriptor.api_version,  # type: ignore[attr-defined]
        "capability_digest": descriptor.computed_capability_digest,  # type: ignore[attr-defined]
        "distribution": descriptor.distribution,  # type: ignore[attr-defined]
        "distribution_version": descriptor.distribution_version,  # type: ignore[attr-defined]
        "entry_point_group": entry_point_group,
        "entry_point_name": descriptor.entry_point_name,  # type: ignore[attr-defined]
        "entry_point_value": descriptor.entry_point_value,  # type: ignore[attr-defined]
        "config": config,
    }


def _binding(config: dict[str, object]) -> PluginBinding:
    return PluginBinding(
        instance="operator",
        component=freeze(
            {
                "identity": PLUGIN_ID,
                "version": PLUGIN_VERSION,
                "variant": "isaaclab",
                "manifest_sha256": "a" * 64,
            }
        ),
        role="control_producer",
        requirements=freeze({}),
        bindings=freeze({}),
        access=freeze({}),
        session=freeze({}),
        config=freeze(config),
    )


async def _wait_until(predicate: Any, timeout_s: float = 1.0) -> None:
    deadline = asyncio.get_running_loop().time() + timeout_s
    while not predicate():
        if asyncio.get_running_loop().time() >= deadline:
            raise TimeoutError("Teleop vertical condition was not reached")
        await asyncio.sleep(0.001)


def test_virtual_input_covers_deadman_watchdog_disconnect_reconnect_and_rollback() -> None:
    async def scenario() -> None:
        kernel = _CanonicalKernel()
        binding = _binding(_config(_script()))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        before_threads = threading.active_count()
        before_fds = len(os.listdir("/proc/self/fd"))
        context = PluginRuntimeContext(
            "run-teleop", "b" * 64, binding, PluginServices({"event.publish": _EventPublisher()})
        )
        await plugin.prepare(context)
        await plugin.start()
        await _wait_until(lambda: plugin.status.submitted_chunks >= 5)
        reasons = tuple(item.reason for item in plugin.status.transitions)
        assert "deadman_released" in reasons
        assert "watchdog_expired" in reasons
        assert "disconnect" in reasons
        assert "reconnect" in reasons
        assert "sequence_rollback" in reasons
        assert "sequence_rollback_latched" in reasons
        rollback_index = reasons.index("sequence_rollback")
        assert "fresh_deadman_edge" not in reasons[rollback_index + 1 : reasons.index("reconnect", rollback_index)]
        assert plugin.status.replaced_chunks >= 1
        assert plugin.status.cancelled_chunks >= 4
        assert len(kernel.chunks) >= 6
        assert all(len(_chunk(chunk).tracks[0].frames[0].values) == 7 for chunk in kernel.chunks)
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()
        await asyncio.sleep(0)
        names = {task.get_name() for task in asyncio.all_tasks() if task is not asyncio.current_task()}
        assert not any(name.startswith("fastsim-teleop-") for name in names)
        assert threading.active_count() == before_threads
        assert len(os.listdir("/proc/self/fd")) <= before_fds + 1
        assert plugin.state is ProducerState.CLOSED
        assert plugin.status.safety is TeleopSafetyState.STOPPED

    asyncio.run(scenario())


def test_host_mailbox_overflow_is_bounded_and_fail_closed() -> None:
    binding = _binding(_config([_frame(1)], queue_capacity=1))
    plugin = TeleopPlugin(
        binding,
        kernel=_CanonicalKernel(),
        driver_loader=lambda _selection: driver_factory(),
        mapping_loader=lambda _selection: mapping_factory(),
    )
    first = DeviceFrame(
        "virtual.1",
        1,
        1,
        time.monotonic_ns(),
        True,
        1.0,
        {"axis.joint1": 0.0},
        {"button.deadman": False},
        {},
    )
    second = DeviceFrame(
        "virtual.1",
        1,
        2,
        time.monotonic_ns(),
        True,
        1.0,
        {"axis.joint1": 0.0},
        {"button.deadman": False},
        {},
    )
    plugin._offer(first)
    plugin._offer(second)
    assert plugin.status.queue_depth == 1
    assert plugin.status.queue_capacity == 1
    assert plugin.status.dropped_frames == 2


def test_host_replaces_mapping_peer_clock_with_its_local_receive_clock() -> None:
    async def scenario() -> None:
        kernel = _CanonicalKernel()
        binding = _binding(_config([_frame(1), _frame(2), _frame(3, deadman=True)]))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: _PeerClockMappingFactory(),
        )
        context = PluginRuntimeContext(
            "run-teleop", "d" * 64, binding, PluginServices({"event.publish": _EventPublisher()})
        )
        try:
            await plugin.prepare(context)
            before = time.monotonic_ns()
            await plugin.start()
            await _wait_until(lambda: plugin.status.submitted_chunks == 1)
            after = time.monotonic_ns()
            chunk = _chunk(kernel.chunks[0])
            assert before <= chunk.produced_at_monotonic_ns <= after
            assert chunk.provenance.details["source_produced_monotonic_ns"] == 1
            assert chunk.provenance.details["host_received_monotonic_ns"] == chunk.produced_at_monotonic_ns
        finally:
            await plugin.stop(PluginStopReason.COMPLETED)
            await plugin.close()

    asyncio.run(scenario())


def test_generation_change_during_mapping_discards_the_old_result_without_failing_the_host() -> None:
    async def scenario() -> None:
        kernel = _GenerationChangeKernel()
        binding = _binding(_config([_frame(1), _frame(2), _frame(3, deadman=True)]))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        context = PluginRuntimeContext(
            "run-teleop", "7" * 64, binding, PluginServices({"event.publish": _EventPublisher()})
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            await _wait_until(
                lambda: (
                    plugin.status.submitted_chunks > 0
                    or "generation_changed_after_mapping" in tuple(item.reason for item in plugin.status.transitions)
                )
            )
            assert kernel.sequence == 2
            assert kernel.chunks == []
            assert plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
            assert "generation_changed_after_mapping" in tuple(item.reason for item in plugin.status.transitions)
        finally:
            await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            await plugin.close()

    asyncio.run(scenario())


def test_host_uses_local_receive_clock_for_peer_device_freshness() -> None:
    async def scenario() -> None:
        kernel = _CanonicalKernel()
        binding = _binding(_config([_frame(1), _frame(2), _frame(3, deadman=True)]))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: _PeerClockDriverFactory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        context = PluginRuntimeContext(
            "run-teleop", "f" * 64, binding, PluginServices({"event.publish": _EventPublisher()})
        )
        try:
            await plugin.prepare(context)
            before = time.monotonic_ns()
            await plugin.start()
            await _wait_until(lambda: plugin.status.submitted_chunks == 1)
            after = time.monotonic_ns()
            status = plugin.status
            assert status.last_source_captured_monotonic_ns == 3
            assert status.last_host_received_monotonic_ns is not None
            assert before <= status.last_host_received_monotonic_ns <= after
            assert "future_timestamp" not in tuple(item.reason for item in status.transitions)
            assert "stale_frame" not in tuple(item.reason for item in status.transitions)
        finally:
            await plugin.stop(PluginStopReason.COMPLETED)
            await plugin.close()

    asyncio.run(scenario())


def test_cancel_failure_escalates_to_kernel_stop_instead_of_leaving_control_started() -> None:
    async def scenario() -> None:
        kernel = _CancelFailKernel()
        binding = _binding(_config([_frame(1), _frame(2), _frame(3, deadman=True)]))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        context = PluginRuntimeContext(
            "run-teleop", "1" * 64, binding, PluginServices({"event.publish": _EventPublisher()})
        )
        await plugin.prepare(context)
        await plugin.start()
        await _wait_until(lambda: plugin.status.submitted_chunks == 1)
        plugin._offer(teleop_plugin_module._InputFault("driver_failed"))
        await _wait_until(lambda: plugin.status.safety is TeleopSafetyState.FAILED)
        status = plugin.status
        assert status.lifecycle is ProducerState.STOPPED
        assert status.last_error_code == "driver_failed;cancel_failed:RuntimeError"
        assert kernel.cancel_calls == 2
        assert kernel.stop_calls == 1
        assert plugin._active is None
        await plugin.stop(PluginStopReason.FAILED)
        await plugin.close()

    asyncio.run(scenario())


def test_synchronous_mapping_call_is_bounded_without_blocking_the_host_loop() -> None:
    async def scenario() -> None:
        release = threading.Event()
        binding = _binding(
            _config(
                [_frame(1), _frame(2), _frame(3, deadman=True)],
                operation_timeout_s=0.01,
            )
        )
        plugin = TeleopPlugin(
            binding,
            kernel=_CanonicalKernel(),
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: _BlockingMappingFactory(release),
        )
        events = _EventPublisher()
        context = PluginRuntimeContext(
            "run-teleop",
            "2" * 64,
            binding,
            PluginServices({"event.publish": events}),
        )
        try:
            await plugin.prepare(context)
            started = asyncio.get_running_loop().time()
            await plugin.start()
            await _wait_until(lambda: plugin.status.safety is TeleopSafetyState.FAILED)
            assert asyncio.get_running_loop().time() - started < 0.2
            assert plugin.status.last_error_code == "mapping_failed:TimeoutError"
            assert plugin.status.active_orphaned_tasks == 1
            assert plugin.status.orphaned_tasks_total == 1
            assert events.events == [
                (
                    "teleop.terminal_failure",
                    {
                        "error_code": "mapping_failed:TimeoutError",
                        "run_termination_supported": False,
                        "safety": "failed",
                        "source": "mapping",
                    },
                )
            ]
        finally:
            release.set()
        await _wait_until(lambda: plugin.status.active_orphaned_tasks == 0)
        await plugin.stop(PluginStopReason.FAILED)
        await plugin.close()

    asyncio.run(scenario())


def test_late_synchronous_factory_result_is_closed_after_timeout() -> None:
    async def scenario() -> None:
        release = threading.Event()
        component = _LateAsyncClosable()
        binding = _binding(_config([_frame(1)]))
        plugin = TeleopPlugin(
            binding,
            kernel=_CanonicalKernel(),
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )

        def create() -> _LateAsyncClosable:
            release.wait()
            return component

        with pytest.raises(TimeoutError, match="Host-owned"):
            await plugin._await_sync_external(
                create,
                name="late-teleop-component",
                timeout_s=0.01,
                late_result_disposer=teleop_plugin_module._dispose_unopened_component,
            )
        assert plugin.status.active_orphaned_tasks == 1
        release.set()
        await _wait_until(lambda: component.closed.is_set() and plugin.status.active_orphaned_tasks == 0)
        plugin._shutdown_sync_executor()

    asyncio.run(scenario())


def test_late_synchronous_factory_disposal_failure_is_observable() -> None:
    async def scenario() -> None:
        release = threading.Event()
        binding = _binding(_config([_frame(1)]))
        plugin = TeleopPlugin(
            binding,
            kernel=_CanonicalKernel(),
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )

        def create() -> _LateAsyncCloseFailure:
            release.wait()
            return _LateAsyncCloseFailure()

        with pytest.raises(TimeoutError, match="Host-owned"):
            await plugin._await_sync_external(
                create,
                name="late-teleop-close-failure",
                timeout_s=0.01,
                late_result_disposer=teleop_plugin_module._dispose_unopened_component,
            )
        release.set()
        await _wait_until(lambda: plugin.status.active_orphaned_tasks == 0)
        assert plugin.status.cleanup_failures == ("late_result_dispose:RuntimeError",)
        assert plugin.status.last_error_code == "late_result_dispose:RuntimeError"
        await plugin.close()

    asyncio.run(scenario())


def test_terminal_driver_fault_survives_mailbox_overflow_in_both_orders() -> None:
    async def scenario() -> None:
        frame = DeviceFrame(
            "virtual.1",
            1,
            1,
            time.monotonic_ns(),
            True,
            1.0,
            {"axis.joint1": 0.0},
            {"button.deadman": False},
            {},
        )
        for first, second in (
            (teleop_plugin_module._InputFault("driver_failed"), frame),
            (frame, teleop_plugin_module._InputFault("driver_failed")),
        ):
            binding = _binding(_config([_frame(1)], queue_capacity=1))
            plugin = TeleopPlugin(
                binding,
                kernel=_CanonicalKernel(),
                driver_loader=lambda _selection: driver_factory(),
                mapping_loader=lambda _selection: mapping_factory(),
            )
            plugin._offer(first)
            plugin._offer(second)
            retained = plugin._queue.get_nowait()
            assert isinstance(retained, teleop_plugin_module._InputFault)
            assert retained.code == "driver_failed"
            await plugin._handle_fault(retained)
            assert plugin.status.last_error_code == "driver_failed"
            assert plugin.status.safety is TeleopSafetyState.FAILED
            assert plugin._stopping is True

    asyncio.run(scenario())


def test_unresponsive_driver_read_fails_closed_and_reports_its_orphan() -> None:
    async def scenario() -> None:
        kernel = _CanonicalKernel()
        driver = _CancellationResistantDriver()
        binding = _binding(_config([_frame(1)]))
        plugin = TeleopPlugin(
            binding,
            kernel=kernel,
            driver_loader=lambda _selection: _CancellationResistantDriverFactory(driver),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        events = _EventPublisher()
        context = PluginRuntimeContext(
            "run-teleop",
            "e" * 64,
            binding,
            PluginServices({"event.publish": events}),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            await _wait_until(lambda: plugin.status.safety is TeleopSafetyState.FAILED)
            assert plugin.status.last_error_code == "driver_read_unresponsive"
            assert plugin.status.active_orphaned_tasks == 1
            assert plugin.status.orphaned_tasks_total == 1
            assert events.events == [
                (
                    "teleop.terminal_failure",
                    {
                        "error_code": "driver_read_unresponsive",
                        "run_termination_supported": False,
                        "safety": "failed",
                        "source": "driver",
                    },
                )
            ]
        finally:
            driver.release.set()
        await _wait_until(lambda: plugin.status.active_orphaned_tasks == 0)
        assert plugin.status.orphaned_tasks_total == 1
        await plugin.stop(PluginStopReason.FAILED)
        await plugin.close()

    asyncio.run(scenario())


def test_driver_exception_reports_exact_terminal_status_and_event() -> None:
    async def scenario() -> None:
        binding = _binding(_config([_frame(1)]))
        events = _EventPublisher()
        plugin = TeleopPlugin(
            binding,
            kernel=_CanonicalKernel(),
            driver_loader=lambda _selection: _FailingDriverFactory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        context = PluginRuntimeContext(
            "run-teleop",
            "8" * 64,
            binding,
            PluginServices({"event.publish": events}),
        )
        await plugin.prepare(context)
        await plugin.start()
        await _wait_until(lambda: plugin.status.safety is TeleopSafetyState.FAILED)
        status = plugin.status
        assert status.last_error_code == "driver_failed:RuntimeError"
        assert status.terminal_failure_source == "driver"
        assert status.terminal_failure_event_published is True
        assert events.events == [
            (
                "teleop.terminal_failure",
                {
                    "error_code": "driver_failed:RuntimeError",
                    "run_termination_supported": False,
                    "safety": "failed",
                    "source": "driver",
                },
            )
        ]
        await plugin.stop(PluginStopReason.FAILED)
        await plugin.close()

    asyncio.run(scenario())
