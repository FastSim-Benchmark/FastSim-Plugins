from __future__ import annotations

import asyncio
from collections.abc import Mapping
from contextlib import suppress
from types import SimpleNamespace

from fastsim.api import (
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
    ScopedControlSession,
)
from fastsim.control import (
    ActuatorResource,
    AppliedControlFrame,
    AuthorityActuationPort,
    ControlAuthorityDriver,
    ControlChunkExecutor,
    ControllerId,
    ControlService,
    ResourceSet,
    SessionPolicy,
    TerminalPolicy,
    WorldDependencyStamp,
    default_passthrough_registry,
)
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim.runtime import (
    BackendObservationProvider,
    BackendTick,
    EntityId,
    ObservationDescriptor,
    ObservationKey,
    RuntimeKernel,
)
from fastsim_control_source_spi import ControlIntentBatch, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame
from fastsim_teleop_mapping_spi import TeleopMappingDescriptor
from fastsim_teleop_virtual_reference import driver_factory, mapping_factory

from fastsim_plugin_teleop import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_teleop.plugin import TeleopPlugin, TeleopSafetyState

_ARM = ActuatorResource("robots.droid", "arm")
_CHANNEL = "robot.joint_position"
_INITIAL = (0.0, -0.2, 0.0, -1.8, 0.0, 1.6, 0.7, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0)
_AXES = tuple(f"panda_joint{index}" for index in range(1, 8))


class _DroidBackend:
    """Small deterministic backend with DROID's canonical 13-joint observation."""

    def __init__(self) -> None:
        self.tick = 0
        self.sim_time_s = 0.0
        self.joints = list(_INITIAL)

    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        self.sim_time_s = 0.0
        self.joints = list(_INITIAL)
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        self.sim_time_s = self.tick / 60.0
        return BackendTick(self.tick, self.sim_time_s)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        assert (entity_id, provider_key) == ("robots.droid", _CHANNEL)
        return tuple(self.joints)

    def close(self) -> None:
        return None


class _DependencyProvider:
    def current(self, *, generation: int, scopes: tuple[str, ...]) -> WorldDependencyStamp:
        return WorldDependencyStamp(
            generation,
            "scene-static",
            "collision-static",
            tuple((scope, f"revision-{scope}") for scope in scopes),
        )


class _DroidActuation(AuthorityActuationPort):
    def __init__(self, backend: _DroidBackend) -> None:
        self.backend = backend
        self.applied: list[tuple[int, str, tuple[float, ...]]] = []

    def apply_control(self, frame: AppliedControlFrame) -> None:
        command = frame.commands[0]
        values = tuple(command.values)
        self.backend.joints[:7] = values
        self.applied.append((frame.apply_tick, frame.chunk_id, values))

    def apply_terminal(self, resources: ResourceSet, policy: TerminalPolicy) -> None:
        del resources, policy

    def controller_converged(self, controller: ControllerId, resource: ActuatorResource) -> bool:
        del controller, resource
        return False


class _AsyncSession:
    """Async public-SPI view over Core's synchronous scoped session."""

    def __init__(self, root: object) -> None:
        self._root = root
        assert isinstance(self, ScopedControlSession)

    @property
    def session_id(self) -> str:
        return self._root.session_id  # type: ignore[attr-defined,no-any-return]

    @property
    def run_id(self) -> str:
        return self._root.run_id  # type: ignore[attr-defined,no-any-return]

    @property
    def source_id(self) -> str:
        return self._root.source_id  # type: ignore[attr-defined,no-any-return]

    @property
    def closed(self) -> bool:
        return self._root.closed  # type: ignore[attr-defined,no-any-return]

    @property
    def state(self) -> object:
        return self._root.state  # type: ignore[attr-defined,no-any-return]

    async def submit(self, chunk: object, *, planning_submission: object | None = None) -> object:
        return await self._root.submit_async(  # type: ignore[attr-defined,no-any-return]
            chunk,
            planning_submission=planning_submission,
        )

    async def cancel(self, chunk_id: str, timeout: float | None = None) -> object:
        return await self._root.cancel_async(chunk_id, timeout)  # type: ignore[attr-defined,no-any-return]

    async def heartbeat(self, timeout: float | None = None) -> object:
        return await self._root.heartbeat_async(timeout)  # type: ignore[attr-defined,no-any-return]

    async def observe(self, timeout: float | None = None) -> object:
        return await self._root.observe_async(timeout)  # type: ignore[attr-defined,no-any-return]

    async def query(self, chunk_id: str, timeout: float | None = None) -> object:
        return await self._root.query_async(chunk_id, timeout)  # type: ignore[attr-defined,no-any-return]

    async def close(self, timeout: float | None = None) -> None:
        await self._root.close_async(timeout)  # type: ignore[attr-defined]


class _ControlService:
    service_id = "fastsim.control@1"

    def __init__(self, session: _AsyncSession) -> None:
        self.session = session

    async def open_session(self, timeout: float | None = None) -> _AsyncSession:
        del timeout
        return self.session


class _Targets:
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
        self.target = ControlTargetDescriptor(
            binding_role="robot",
            entity_id="robots.droid",
            resource_group="arm",
            controller_ids=("joint.passthrough@1",),
            controller_executions=(
                ControlControllerExecutionDescriptor(
                    "joint.passthrough@1",
                    (TerminalPolicy.HOLD.value,),
                    False,
                ),
            ),
            command_space_ids=("joint.position@1",),
            command_spaces=(command,),
            max_command_rate_hz=60.0,
        )

    @property
    def descriptors(self) -> tuple[ControlTargetDescriptor, ...]:
        return (self.target,)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        if (binding_role, resource_group) != ("robot", "arm"):
            raise KeyError((binding_role, resource_group))
        return self.target


class _Events:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.events: list[tuple[str, Mapping[str, object]]] = []

    def publish(self, topic: str, payload: Mapping[str, object] | None = None) -> object:
        self.events.append((topic, {} if payload is None else dict(payload)))
        return object()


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
    delay_s: float = 0.005,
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


def _binding(*, frames_override: list[dict[str, object]] | None = None) -> PluginBinding:
    driver = driver_factory().descriptor
    mapping = mapping_factory().descriptor
    frames = frames_override or [
        _frame(1),
        _frame(2),
        _frame(3, deadman=True, axis=0.5),
        _frame(4, deadman=True, axis=-0.25, pose_x=0.2, delay_s=0.015),
        _frame(5, deadman=False, delay_s=0.02),
        _frame(6, deadman=True, axis=-0.2),
        _frame(7, deadman=True, axis=0.3, delay_s=0.12),
        _frame(8),
        _frame(9, deadman=True, pose_x=-0.1),
        _frame(10, connected=False, delay_s=0.02),
        _frame(1, epoch=2, deadman=True, axis=0.5),
        _frame(2, epoch=2),
        _frame(3, epoch=2, deadman=True, axis=0.1),
        _frame(2, epoch=2, deadman=True, axis=0.1, delay_s=0.02),
        _frame(4, epoch=2),
        _frame(1, epoch=3, deadman=True, axis=0.7),
        _frame(2, epoch=3),
        _frame(3, epoch=3, deadman=True, axis=-0.4),
        _frame(4, epoch=3, deadman=False, delay_s=0.02),
    ]
    config = {
        "device": _component_lock(
            driver,
            "fastsim.teleop_drivers",
            {"device_id": "virtual.droid", "frames": frames, "queue_capacity": len(frames)},
        ),
        "mapping": _component_lock(
            mapping,
            "fastsim.teleop_mappings",
            {
                "axis_scale": 0.8,
                "hold_s": 10.0,
                "joint_indices": [0, 1, 2, 3, 4, 5, 6],
                "pose_scale": 0.5,
            },
        ),
        "deadman": {"signal": "button.deadman", "watchdog_ms": 50.0, "neutral_epsilon": 0.001},
        "observations": {"mode": "explicit", "channels": {"joint_state": _CHANNEL}},
        "queues": {"device_frames": 8},
        "runtime": {
            "operation_timeout_s": 1.0,
            "cleanup_timeout_s": 1.0,
            "heartbeat_interval_s": 0.1,
            "task_shutdown_timeout_s": 1.0,
        },
    }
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
        bindings=freeze({"robot": "robots.droid"}),
        access=freeze({}),
        session=freeze({}),
        config=freeze(config),
    )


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


class _FailingMapping:
    def __init__(self, config: Mapping[str, object], *, fail_sequence: int) -> None:
        self._delegate = mapping_factory().create(config)
        self._fail_sequence = fail_sequence

    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return self._delegate.descriptor

    def reset(self) -> None:
        self._delegate.reset()

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None:
        if frame.sequence == self._fail_sequence:
            raise RuntimeError("injected mapping failure")
        return self._delegate.map_frame(frame, observation)

    def close(self) -> None:
        self._delegate.close()


class _FailingMappingFactory:
    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return mapping_factory().descriptor

    def create(self, config: Mapping[str, object]) -> _FailingMapping:
        return _FailingMapping(config, fail_sequence=4)


def test_virtual_teleop_full_safety_sequence_drives_droid_through_real_core_executor() -> None:
    async def scenario() -> None:
        backend = _DroidBackend()
        actuation = _DroidActuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-teleop-core",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 19, "physics_hz": 60.0}),
            backend,
            run_id="run-teleop-core",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="robot.joint-position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.isaaclab",
                    provider_version="1.0.0",
                )
            )
        )
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:teleop",
                    source_id="operator",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding()
        plugin = TeleopPlugin(
            binding,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: mapping_factory(),
        )
        events = _Events()
        context = PluginRuntimeContext(
            "run-teleop-core",
            "b" * 64,
            binding,
            PluginServices(
                {
                    "control": _ControlService(session),
                    "control.targets": _Targets(),
                    "event.publish": events,
                }
            ),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            for _ in range(600):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.002)
                if plugin.status.cancelled_chunks >= 5 and plugin.status.safety is TeleopSafetyState.DISARMED:
                    break
            assert plugin.status.cancelled_chunks >= 5 and plugin.status.safety is TeleopSafetyState.DISARMED, (
                plugin.status.submitted_chunks,
                plugin.status.replaced_chunks,
                plugin.status.cancelled_chunks,
                plugin.status.safety,
                tuple(item.reason for item in plugin.status.transitions),
            )
            checkpoint = plugin.status
            reasons = tuple(item.reason for item in checkpoint.transitions)
            assert checkpoint.last_error_code == "watchdog_expired"
            assert checkpoint.submitted_chunks == 5
            assert checkpoint.replaced_chunks == 1
            assert checkpoint.cancelled_chunks == 5
            assert "deadman_released" in reasons
            assert "watchdog_expired" in reasons
            assert "input_resumed" in reasons
            assert "disconnect" in reasons
            assert "reconnect" in reasons
            assert "sequence_rollback" in reasons
            assert "sequence_rollback_latched" in reasons
            rollback_index = reasons.index("sequence_rollback")
            next_reconnect = reasons.index("reconnect", rollback_index)
            assert "fresh_deadman_edge" not in reasons[rollback_index + 1 : next_reconnect]
            assert actuation.applied
            assert all(len(values) == 7 for _, _, values in actuation.applied)
            chunk_ids = {chunk_id for _, chunk_id, _ in actuation.applied}
            assert "teleop-1-3" in chunk_ids
            assert "teleop-1-4" in chunk_ids
            assert "teleop-2-3" in chunk_ids
            assert "teleop-3-3" in chunk_ids
            assert tuple(backend.joints[:7]) != _INITIAL[:7]
            assert any(values[0] > _INITIAL[0] for _, _, values in actuation.applied)
            assert any(values[1] > _INITIAL[1] for _, _, values in actuation.applied)
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)

    asyncio.run(scenario())


def test_mapping_failure_cancels_only_the_host_chunk_without_closing_its_core_session() -> None:
    async def scenario() -> None:
        backend = _DroidBackend()
        actuation = _DroidActuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-teleop-fail-safe",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 23, "physics_hz": 60.0}),
            backend,
            run_id="run-teleop-fail-safe",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="robot.joint-position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.isaaclab",
                    provider_version="1.0.0",
                )
            )
        )
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:teleop-fail-safe",
                    source_id="operator",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding(
            frames_override=[
                _frame(1),
                _frame(2),
                _frame(3, deadman=True, axis=0.6),
                _frame(4, deadman=True, axis=-0.4, delay_s=0.02),
            ]
        )
        plugin = TeleopPlugin(
            binding,
            driver_loader=lambda _selection: driver_factory(),
            mapping_loader=lambda _selection: _FailingMappingFactory(),
        )
        events = _Events()
        context = PluginRuntimeContext(
            "run-teleop-fail-safe",
            "c" * 64,
            binding,
            PluginServices(
                {
                    "control": _ControlService(session),
                    "control.targets": _Targets(),
                    "event.publish": events,
                }
            ),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            for _ in range(300):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.002)
                if plugin.status.safety is TeleopSafetyState.FAILED:
                    break
            failed = plugin.status
            assert failed.safety is TeleopSafetyState.FAILED
            assert failed.submitted_chunks == 1
            assert failed.cancelled_chunks == 1
            assert failed.last_error_code == "mapping_failed:RuntimeError"
            assert failed.terminal_failure_source == "mapping"
            assert failed.terminal_failure_event_published is True
            assert events.events == [
                (
                    "teleop.terminal_failure",
                    {
                        "error_code": "mapping_failed:RuntimeError",
                        "run_termination_supported": False,
                        "safety": "failed",
                        "source": "mapping",
                    },
                )
            ]
            assert not session.closed
            await session.heartbeat(1.0)

            applied_after_cancel = len(actuation.applied)
            for _ in range(8):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
            assert len(actuation.applied) == applied_after_cancel
            assert not session.closed
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.FAILED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)

    asyncio.run(scenario())
