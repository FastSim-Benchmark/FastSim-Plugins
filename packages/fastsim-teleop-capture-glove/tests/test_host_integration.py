"""Real POSIX bytes through the glove SPIs, Teleop Host, and public Core control.

The backend below is an in-memory public RuntimeKernel/AuthorityActuationPort
fixture. Its synthetic signs, encoder zeroes, and model zeroes test the software
contract; they are not calibration evidence for the physical glove or its USD.
"""

from __future__ import annotations

import asyncio
import math
import os
from collections.abc import AsyncIterator, Callable, Mapping
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from types import SimpleNamespace

import pytest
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
    ControlChunk,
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
from fastsim_plugin_teleop import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_teleop.plugin import TeleopPlugin, TeleopSafetyState

from fastsim_teleop_capture_glove import driver_factory, mapping_factory
from fastsim_teleop_capture_glove.driver import CHANNELS, CaptureGloveSerialDriver

pytestmark = pytest.mark.skipif(os.name != "posix", reason="serial integration requires POSIX PTYs")

_RUN_ID = "run-capture-glove-serial"
_ENTITY = "robots.glove"
_CHANNEL = "glove.joint_position"
_JOINTS = tuple(f"joint_{index:02d}" for index in range(29))
_RESOURCE = ActuatorResource(_ENTITY, "glove")
_ENCODER_ZEROES = tuple(float((355 + index) % 360) for index in range(28))
_DELTAS = (10.0, *(0.1 * (index + 1) * (-1 if index % 3 == 0 else 1) for index in range(1, 28)))


def _mapping_config() -> dict[str, object]:
    return {
        "binding_role": "robot",
        "resource_group": "glove",
        "joint_names": list(_JOINTS),
        "channels": {
            axis: {
                "joint_name": _JOINTS[27 - index],
                "sign": -1 if index % 2 == 0 else 1,
                "model_zero_rad": 0.01 * (index - 14),
            }
            for index, axis in enumerate(CHANNELS)
        },
        "unobserved": {"joint_name": _JOINTS[28], "position_rad": -0.25},
        "limits_rad": {joint: [-2.0, 2.0] for joint in _JOINTS},
        "hold_s": 1.0,
    }


def _expected_positions(deltas: tuple[float, ...]) -> tuple[float, ...]:
    positions = [-0.25] * 29
    for index, delta in enumerate(deltas):
        sign = -1 if index % 2 == 0 else 1
        positions[27 - index] = 0.01 * (index - 14) + sign * math.radians(delta)
    return tuple(positions)


class _Backend:
    def __init__(self) -> None:
        self.tick = 0
        self.joints = (0.0,) * 29

    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        self.joints = (0.0,) * 29
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        return BackendTick(self.tick, self.tick / 60.0)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        assert (entity_id, provider_key) == (_ENTITY, _CHANNEL)
        return self.joints

    def close(self) -> None:
        pass


class _Dependencies:
    def current(self, *, generation: int, scopes: tuple[str, ...]) -> WorldDependencyStamp:
        return WorldDependencyStamp(
            generation, "scene-static", "collision-static", tuple((scope, "unchanged") for scope in scopes)
        )


class _Actuation(AuthorityActuationPort):
    def __init__(self, backend: _Backend) -> None:
        self.backend = backend
        self.applied: list[AppliedControlFrame] = []

    def apply_control(self, frame: AppliedControlFrame) -> None:
        assert len(frame.commands) == 1
        self.backend.joints = tuple(frame.commands[0].values)
        self.applied.append(frame)

    def apply_terminal(self, resources: ResourceSet, policy: TerminalPolicy) -> None:
        assert resources == ResourceSet((_RESOURCE,))
        assert policy is TerminalPolicy.HOLD

    def controller_converged(self, controller: ControllerId, resource: ActuatorResource) -> bool:
        del controller, resource
        return False


class _Session:
    """Public async scoped-session facade; Core owns admission and execution."""

    def __init__(self, root: object, activity: asyncio.Event) -> None:
        self.root = root
        self.activity = activity
        self.chunks: list[ControlChunk] = []
        self.cancelled: list[str] = []
        assert isinstance(self, ScopedControlSession)

    @property
    def session_id(self):
        return self.root.session_id

    @property
    def run_id(self):
        return self.root.run_id

    @property
    def source_id(self):
        return self.root.source_id

    @property
    def closed(self):
        return self.root.closed

    @property
    def state(self):
        return self.root.state

    async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
        submission = await self.root.submit_async(chunk, planning_submission=planning_submission)
        self.chunks.append(chunk)
        self.activity.set()
        return submission

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        result = await self.root.cancel_async(chunk_id, timeout)
        self.cancelled.append(chunk_id)
        self.activity.set()
        return result

    async def heartbeat(self, timeout: float | None = None):
        return await self.root.heartbeat_async(timeout)

    async def observe(self, timeout: float | None = None):
        return await self.root.observe_async(timeout)

    async def query(self, chunk_id: str, timeout: float | None = None):
        return await self.root.query_async(chunk_id, timeout)

    async def close(self, timeout: float | None = None) -> None:
        await self.root.close_async(timeout)


class _Control:
    service_id = "fastsim.control@1"

    def __init__(self, session: _Session) -> None:
        self.session = session

    async def open_session(self, timeout: float | None = None) -> _Session:
        del timeout
        return self.session


class _Targets:
    service_id = "fastsim.control.targets@1"

    def __init__(self) -> None:
        command = ControlCommandSpaceDescriptor(
            command_space_id="joint.position@1",
            controller_ids=("joint.passthrough@1",),
            axes=tuple(ControlAxisDescriptor(joint, ("rad",)) for joint in _JOINTS),
            frame_requirement="forbidden",
            allowed_frames=None,
            default_frame=None,
            required_semantics={},
            unit_rule="exact",
            supports_linear=True,
        )
        self.target = ControlTargetDescriptor(
            binding_role="robot",
            entity_id=_ENTITY,
            resource_group="glove",
            controller_ids=("joint.passthrough@1",),
            controller_executions=(ControlControllerExecutionDescriptor("joint.passthrough@1", ("hold",), False),),
            command_space_ids=("joint.position@1",),
            command_spaces=(command,),
            max_command_rate_hz=60.0,
        )

    @property
    def descriptors(self) -> tuple[ControlTargetDescriptor, ...]:
        return (self.target,)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        if (binding_role, resource_group) != ("robot", "glove"):
            raise KeyError((binding_role, resource_group))
        return self.target


class _Events:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.events: list[tuple[str, Mapping[str, object]]] = []

    def publish(self, topic: str, payload: Mapping[str, object] | None = None) -> object:
        self.events.append((topic, {} if payload is None else dict(payload)))
        return object()


class _DriverProbe:
    """Retain the actual driver only to inspect its public health/diagnostics."""

    descriptor = driver_factory().descriptor

    def __init__(self) -> None:
        self.driver: CaptureGloveSerialDriver | None = None

    def create(self, config: Mapping[str, object]) -> CaptureGloveSerialDriver:
        self.driver = driver_factory().create(config)
        return self.driver


def _component_lock(descriptor, group: str, config: dict[str, object]) -> dict[str, object]:
    return {
        "schema": "fastsim-config-component-lock/1",
        "identity": descriptor.component_id,
        "version": descriptor.component_version,
        "variant": "*",
        "manifest_sha256": "c" * 64,
        "api_version": descriptor.api_version,
        "capability_digest": descriptor.computed_capability_digest,
        "distribution": descriptor.distribution,
        "distribution_version": descriptor.distribution_version,
        "entry_point_group": group,
        "entry_point_name": descriptor.entry_point_name,
        "entry_point_value": descriptor.entry_point_value,
        "config": config,
    }


def _binding(port: str, enable_file: Path) -> PluginBinding:
    config = {
        "device": _component_lock(
            driver_factory().descriptor,
            "fastsim.teleop_drivers",
            {
                "device_id": "fixture.capture_glove",
                "port": port,
                "baud_rate": 115200,
                "sensor_zero_degrees": list(_ENCODER_ZEROES),
                "enable_file": str(enable_file),
                "max_line_bytes": 4096,
            },
        ),
        "mapping": _component_lock(mapping_factory().descriptor, "fastsim.teleop_mappings", _mapping_config()),
        "deadman": {"signal": "button.deadman", "watchdog_ms": 200.0, "neutral_epsilon": 0.001},
        "observations": {"mode": "explicit", "channels": {}},
        "queues": {"device_frames": 8},
        "runtime": {
            "operation_timeout_s": 1.0,
            "cleanup_timeout_s": 1.0,
            "heartbeat_interval_s": 0.05,
            "task_shutdown_timeout_s": 1.0,
        },
    }
    return PluginBinding(
        instance="operator",
        component=freeze(
            {"identity": PLUGIN_ID, "version": PLUGIN_VERSION, "variant": "fixture", "manifest_sha256": "a" * 64}
        ),
        role="control_producer",
        requirements=freeze({}),
        bindings=freeze({"robot": _ENTITY}),
        access=freeze({}),
        session=freeze({}),
        config=freeze(config),
    )


class _Harness:
    def __init__(self, tmp_path: Path) -> None:
        self.master, slave = os.openpty()
        port = os.ttyname(slave)
        os.close(slave)  # Driver's TIOCEXCL must own the only slave descriptor.
        self.enable_file = tmp_path / "operator-enable"
        self.enable_file.write_text("released\n", encoding="ascii")
        self.activity = asyncio.Event()
        self.backend = _Backend()
        self.actuation = _Actuation(self.backend)
        self.executor = ControlChunkExecutor(
            _RUN_ID,
            controller_registry=default_passthrough_registry(),
            dependency_provider=_Dependencies(),
            authority_submitter=lambda command, **kwargs: self.runtime.submit_authority(command, **kwargs),
        )
        self.runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 23, "physics_hz": 60.0}),
            self.backend,
            run_id=_RUN_ID,
            authority_participants=(ControlAuthorityDriver(self.executor, self.actuation).participant_spec(),),
        )
        self.runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId(_ENTITY),
                    schema="robot.joint-position@1",
                    shape=(29,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="capture-glove-test",
                    provider_version="1.0.0",
                )
            )
        )
        self.executor.request_start().result(1.0)
        self.runtime.prepare(timeout=1.0)
        self.runtime.start(timeout=1.0)
        self.runtime.pause(timeout=1.0)
        self.runtime.reset(timeout=1.0)
        root = (
            ControlService(self.executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:glove-test",
                    source_id="operator",
                    allowed_resources=ResourceSet((_RESOURCE,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        self.session = _Session(root, self.activity)
        self.driver_probe = _DriverProbe()
        binding = _binding(port, self.enable_file)
        self.plugin = TeleopPlugin(
            binding,
            driver_loader=lambda _: self.driver_probe,
            mapping_loader=lambda _: mapping_factory(),
        )
        self.events = _Events()
        self.context = PluginRuntimeContext(
            _RUN_ID,
            "b" * 64,
            binding,
            PluginServices(
                {"control": _Control(self.session), "control.targets": _Targets(), "event.publish": self.events}
            ),
        )
        self.sequence = 0

    @property
    def driver(self) -> CaptureGloveSerialDriver:
        assert self.driver_probe.driver is not None
        return self.driver_probe.driver

    async def until(self, predicate: Callable[[], bool], *, timeout_s: float = 2.0) -> None:
        # Advance public authority work while polling a bounded predicate. The
        # event wakes promptly for real submit/cancel activity; no fixed sleep
        # is used as evidence that a background operation completed.
        async with asyncio.timeout(timeout_s):
            while not predicate():
                await asyncio.to_thread(self.runtime.single_step, timeout=1.0)
                with suppress(TimeoutError):
                    await asyncio.wait_for(self.activity.wait(), timeout=0.005)
                self.activity.clear()

    async def mag(self, deltas: tuple[float, ...], *, pressed: bool) -> None:
        self.enable_file.write_text("pressed\n" if pressed else "released\n", encoding="ascii")
        self.sequence += 1
        angles = tuple((zero + delta) % 360.0 for zero, delta in zip(_ENCODER_ZEROES, deltas, strict=True))
        line = f"MAG,{self.sequence / 100.0:.6f}," + ",".join(f"{value:.6f}" for value in angles) + "\r\n"
        assert os.write(self.master, line.encode("ascii")) == len(line)
        await self.until(lambda: self.plugin.status.last_device_sequence == self.sequence)

    async def arm(self) -> None:
        await self.mag((0.0,) * 28, pressed=False)
        await self.mag((0.0,) * 28, pressed=False)
        await self.until(lambda: self.plugin.status.safety is TeleopSafetyState.DISARMED)
        await self.mag(_DELTAS, pressed=True)
        await self.until(lambda: self.plugin.status.submitted_chunks == 1)
        await self.until(lambda: bool(self.actuation.applied))
        assert self.plugin.status.safety is TeleopSafetyState.ARMED

    def disconnect(self) -> None:
        os.close(self.master)
        self.master = -1


@asynccontextmanager
async def _running(tmp_path: Path) -> AsyncIterator[_Harness]:
    harness = _Harness(tmp_path)
    try:
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        yield harness
    finally:
        try:
            await harness.plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        finally:
            try:
                await harness.plugin.close()
            finally:
                try:
                    await asyncio.to_thread(harness.runtime.close, timeout=1.0)
                finally:
                    await asyncio.to_thread(harness.executor.request_close().result, 1.0)
                    if harness.master != -1:
                        harness.disconnect()


async def test_pty_neutral_release_press_submits_all_29_calibrated_radians_and_release_cancels(tmp_path: Path) -> None:
    async with _running(tmp_path) as h:
        await h.mag((0.0,) * 28, pressed=True)
        await h.mag(_DELTAS, pressed=True)
        await h.mag(_DELTAS, pressed=False)
        assert h.plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
        assert not h.session.chunks

        await h.mag((0.0,) * 28, pressed=False)
        await h.until(lambda: h.plugin.status.safety is TeleopSafetyState.DISARMED)
        assert not h.session.chunks
        await h.mag(_DELTAS, pressed=True)
        await h.until(lambda: h.plugin.status.submitted_chunks == 1)
        await h.until(lambda: bool(h.actuation.applied))

        chunk = h.session.chunks[0]
        assert isinstance(chunk, ControlChunk)
        assert chunk.session_id == h.session.session_id
        assert chunk.run_id == _RUN_ID
        assert tuple(chunk.resources) == (_RESOURCE,)
        assert len(chunk.tracks) == 1
        assert chunk.tracks[0].frames[0].axes == _JOINTS
        assert chunk.tracks[0].frames[0].units == ("rad",) * 29
        assert chunk.tracks[0].frames[0].values == pytest.approx(_expected_positions(_DELTAS))
        assert h.backend.joints == pytest.approx(_expected_positions(_DELTAS))
        assert h.backend.joints[28] == -0.25

        successor_deltas = tuple(delta * 0.5 for delta in _DELTAS)
        await h.mag(successor_deltas, pressed=True)
        await h.until(lambda: h.plugin.status.replaced_chunks == 1)
        successor = h.session.chunks[-1]
        await h.until(lambda: any(frame.chunk_id == successor.chunk_id for frame in h.actuation.applied))
        assert len(h.session.chunks) == 2
        assert successor.chunk_id != chunk.chunk_id
        assert h.backend.joints == pytest.approx(_expected_positions(successor_deltas))

        await h.mag((0.0,) * 28, pressed=False)
        await h.until(lambda: h.plugin.status.cancelled_chunks == 1)
        assert h.plugin.status.safety is TeleopSafetyState.DISARMED
        assert h.session.cancelled == [successor.chunk_id]
        assert not h.session.closed
        count = len(h.actuation.applied)
        for _ in range(3):
            await asyncio.to_thread(h.runtime.single_step, timeout=1.0)
        assert len(h.actuation.applied) == count


@pytest.mark.parametrize("irrelevant_input", [False, True], ids=["missing-packets", "bad-or-non-mag-packets"])
async def test_only_new_valid_mag_refreshes_watchdog_and_expiry_cancels(tmp_path: Path, irrelevant_input: bool) -> None:
    async with _running(tmp_path) as h:
        await h.arm()
        received = h.plugin.status.last_host_received_monotonic_ns
        sequence = h.driver.health.last_sequence
        if irrelevant_input:
            payload = b"MAG,0.04,not-a-number\r\nIMU,0.04,1,2,3,4,5,6\r\nFOR,0,0,,0,0,,0,0,,0,0,,0,0,\r\n"
            assert os.write(h.master, payload) == len(payload)
            await h.until(lambda: h.driver.diagnostics["invalid_lines"] == 1)
        await h.until(lambda: h.plugin.status.cancelled_chunks == 1)
        assert h.plugin.status.last_error_code == "watchdog_expired"
        assert h.plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
        assert h.plugin.status.last_host_received_monotonic_ns == received
        assert h.driver.health.last_sequence == sequence
        assert h.driver.health.connected is True
        assert len(h.session.chunks) == 1
        assert h.session.cancelled == [h.session.chunks[0].chunk_id]
        assert not h.session.closed


async def test_pty_eof_reports_disconnect_and_cancels_public_control(tmp_path: Path) -> None:
    async with _running(tmp_path) as h:
        await h.arm()
        h.disconnect()
        await h.until(lambda: h.plugin.status.cancelled_chunks == 1)
        await h.until(lambda: h.plugin.status.safety is TeleopSafetyState.FAILED)
        assert h.driver.health.connected is False
        assert h.driver.health.error_code == "serial_disconnected"
        assert "disconnect" in tuple(transition.reason for transition in h.plugin.status.transitions)
        assert h.plugin.status.terminal_failure_source == "driver"
        assert h.session.cancelled == [h.session.chunks[0].chunk_id]
        assert len(h.session.chunks) == 1
        assert not h.session.closed


async def test_out_of_limit_mag_fails_mapping_and_cancels_without_clipping(tmp_path: Path) -> None:
    async with _running(tmp_path) as h:
        await h.arm()
        await h.mag((179.0, *(0.0 for _ in range(27))), pressed=True)
        await h.until(lambda: h.plugin.status.safety is TeleopSafetyState.FAILED)
        assert h.plugin.status.last_error_code == "mapping_failed:ValueError"
        assert h.plugin.status.terminal_failure_source == "mapping"
        assert h.plugin.status.cancelled_chunks == 1
        assert len(h.session.chunks) == 1
        assert h.session.cancelled == [h.session.chunks[0].chunk_id]
        assert all(abs(value) < 2.0 for frame in h.actuation.applied for value in frame.commands[0].values)
        assert not h.session.closed
        assert h.events.events[0][0] == "teleop.terminal_failure"
