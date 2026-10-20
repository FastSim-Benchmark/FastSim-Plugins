"""Optional Host tests cover held request/admission boundaries and cleanup."""

from __future__ import annotations

import asyncio
import hashlib
import importlib.util
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastsim.api.physics_pause import PhysicsPauseLease, PhysicsPauseSnapshot
from fastsim.control import ChunkResult, ChunkStatus, TrackResult
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError
from fastsim_control_producer import ExecutionHandle, GenerationFence, ProducerState

from fastsim_plugin_model.factory import plugin_factory as default_factory
from fastsim_plugin_model.paused_contract import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_model.paused_factory import plugin_factory
from fastsim_plugin_model.paused_inference import PausedInferenceCoordinator
from fastsim_plugin_model.paused_plugin import PausedModelPlugin

_spec = importlib.util.spec_from_file_location(
    "paused_host_helpers", Path(__file__).with_name("test_model_host_vertical.py")
)
assert _spec is not None and _spec.loader is not None
h = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(h)


def _binding(**kwargs):
    binding = h._binding("tcp://127.0.0.1:1", mode="sequential", max_requests=2, **kwargs)
    component = {**dict(binding.component), "identity": PLUGIN_ID, "version": PLUGIN_VERSION}
    return replace(binding, component=freeze(component))


class _Events:
    service_id = "fastsim.event.publish@1"

    def __init__(self):
        self.events = []

    def publish(self, topic, payload=None):
        self.events.append((topic, dict(payload or {})))


class _Kernel:
    state = ProducerState.STARTED

    def __init__(self):
        self.context = h._unit_context()
        self.fence = GenerationFence()
        self.candidates = []
        self.cancelled = []
        self.fail_submit = False

    async def observe(self):
        return self.context, self.fence.update(self.context)

    def build(self, candidate, *, generation_token):
        self.fence.require_current(generation_token)
        self.candidates.append(candidate)
        return SimpleNamespace(chunk_id=candidate.candidate_id)

    async def submit(self, chunk):
        if self.fail_submit:
            raise RuntimeError("admission rejected")
        return ExecutionHandle(chunk.chunk_id, "model-session", (h._ARM,))

    async def wait_terminal(self, handle):
        return ChunkResult(
            handle.chunk_id,
            handle.session_id,
            ChunkStatus.SUCCEEDED,
            1,
            1,
            1,
            self.context.observation.sim_tick,
            40,
            40,
            40,
            (TrackResult("arm", 40, 40, 40, 39),),
            None,
        )

    async def cancel(self, handle):
        self.cancelled.append(handle.chunk_id)
        return await self.wait_terminal(handle)

    async def stop(self):
        self.state = ProducerState.STOPPED

    async def close(self):
        self.state = ProducerState.CLOSED


class _Pause:
    service_id = "fastsim.physics.pause@1"

    def __init__(self, kernel):
        self.kernel = kernel
        self.active = False
        self.channels = ()
        self.release_calls = 0
        self.execute_calls = 0
        self.fail_execute = False

    async def acquire(self, channels, *, generation=None, timeout_s=30.0):
        del timeout_s
        self.active = True
        self.channels = channels
        context = self.kernel.context
        assert generation == context.generation
        return PhysicsPauseLease(
            context.run_id,
            context.generation,
            context.observation.sim_tick,
            context.observation.sim_time_s,
            channels,
            "test-lease",
        )

    async def snapshot(self, lease):
        assert self.active
        context = self.kernel.context
        return PhysicsPauseSnapshot(
            lease.run_id, context.generation, context.observation.sim_tick, context.observation.sim_time_s
        )

    async def align(self, lease, observation_channels=None, *, timeout_s=30.0):
        del observation_channels, timeout_s
        return await self.snapshot(lease)

    async def execute(self, lease, session_id, chunk_id, *, timeout_s=300.0):
        del session_id, chunk_id, timeout_s
        assert self.active
        assert self.kernel.candidates[-1].execution.idle.kind.value == "pause_at_boundary"
        if self.fail_execute:
            raise TimeoutError("chunk timeout")
        self.execute_calls += 1
        self.kernel.context = h._unit_context(
            generation=self.kernel.context.generation, sequence=self.kernel.context.observation.sim_tick + 40
        )
        return await self.snapshot(lease)

    async def release(self, lease):
        del lease
        self.active = False
        self.release_calls += 1


class _Transport(h._ValidReferenceTransport):
    def __init__(self, pause, *, mode="ok", delay_s=0.01):
        super().__init__(delay_s=delay_s)
        self.pause = pause
        self.mode = mode
        self.entered = asyncio.Event()
        self.cancel_calls = 0

    async def infer(self, request):
        self.entered.set()
        assert self.pause.active
        before = self.pause.kernel.context.observation.sim_tick
        if self.mode == "error":
            raise ValueError("model failure")
        if self.mode == "hang":
            await asyncio.Event().wait()
        result = await super().infer(request)
        assert before == self.pause.kernel.context.observation.sim_tick
        return result

    async def cancel(self, request_id, timeout_s=None):
        del request_id, timeout_s
        self.cancel_calls += 1
        return True


class _Adapter(h._WrappedAdapter):
    def __init__(self, pause, *, decode_error=False):
        super().__init__()
        self.pause = pause
        self.decode_error = decode_error

    def build_request(self, observation, **kwargs):
        assert self.pause.active
        return super().build_request(observation, **kwargs)

    def decode_response(self, response, *, observation):
        assert self.pause.active
        if self.decode_error:
            raise ValueError("decode failure")
        return super().decode_response(response, observation=observation)


def _host(*, mode="ok", timeout_s=0.2, decode_error=False):
    kernel, events = _Kernel(), _Events()
    pause = _Pause(kernel)
    adapter = _Adapter(pause, decode_error=decode_error)
    transport = _Transport(pause, mode=mode)
    plugin = PausedModelPlugin(_binding(inference_timeout_s=timeout_s), loader=h._DirectLoader())
    plugin._kernel = kernel
    plugin._adapter = adapter
    plugin._transport = transport
    plugin._request_codec = adapter.descriptor.request_codecs[0]
    plugin._response_codec = adapter.descriptor.response_codecs[0]
    plugin._pause = PausedInferenceCoordinator(pause, events)
    return plugin, kernel, pause, transport, events


def test_optional_factory_does_not_replace_default_or_mutate_original_host():
    assert default_factory().descriptor.plugin_id == "plugin://fastsim/model"
    assert default_factory().descriptor.plugin_version == "0.2.9"
    assert plugin_factory().descriptor.plugin_id == PLUGIN_ID
    original = Path(__file__).parents[1] / "src/fastsim_plugin_model/plugin.py"
    assert (
        hashlib.sha256(original.read_bytes()).hexdigest()
        == "540e4285d8203472c463b737e91089ec4fdcc59f034214a6454618a15dc73c8b"
    )


def test_optional_host_rejects_receding_horizon():
    binding = _binding()
    config = {**dict(binding.config), "scheduling": {**dict(binding.config["scheduling"]), "mode": "receding_horizon"}}
    with pytest.raises(PluginContractError, match="sequential"):
        PausedModelPlugin(replace(binding, config=freeze(config)))


def test_holds_observation_decode_and_admission_executes_two_chunks_and_releases():
    async def scenario():
        plugin, kernel, pause, transport, events = _host()
        try:
            await plugin._run()
            assert plugin.status.responses == plugin.status.completed_chunks == 2
            assert transport.infer_calls == pause.execute_calls == 2
            assert pause.release_calls == 1 and not pause.active
            assert plugin.pause_status.executions == 2
            assert plugin.pause_status.active is False
            before = [payload["last_tick"] for _, payload in events.events if payload["stage"] == "before_inference"]
            after = [payload["last_tick"] for _, payload in events.events if payload["stage"] == "after_inference"]
            assert before == after == [1, 41]
            assert all(candidate.execution.idle.kind.value == "pause_at_boundary" for candidate in kernel.candidates)
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "mode,decode_error,fail_submit,fail_execute,error",
    [
        ("error", False, False, False, ValueError),
        ("hang", False, False, False, TimeoutError),
        ("ok", True, False, False, ValueError),
        ("ok", False, True, False, RuntimeError),
        ("ok", False, False, True, TimeoutError),
    ],
)
def test_failures_cancel_owned_chunk_and_release_pause(mode, decode_error, fail_submit, fail_execute, error):
    async def scenario():
        plugin, kernel, pause, transport, _ = _host(mode=mode, timeout_s=0.04, decode_error=decode_error)
        kernel.fail_submit, pause.fail_execute = fail_submit, fail_execute
        try:
            with pytest.raises(error):
                await plugin._run()
            assert not pause.active and pause.release_calls == 1
            assert plugin.pause_status.active is False
            if mode == "hang":
                assert transport.cancel_calls == 1
            if fail_execute:
                assert len(kernel.cancelled) == 1
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_stop_during_inference_releases_pause_and_cancels_request():
    async def scenario():
        plugin, _, pause, transport, _ = _host(mode="hang")
        task = asyncio.create_task(plugin._run())
        await transport.entered.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert not pause.active and pause.release_calls == 1
        assert transport.cancel_calls == 1
        await plugin.close()

    asyncio.run(scenario())


def test_observation_tick_drift_is_rejected_before_model_request():
    async def scenario():
        plugin, _, _, transport, _ = _host()
        coordinator = plugin._pause
        await coordinator.acquire((h._CHANNEL,), generation=1, timeout_s=1)
        with pytest.raises(RuntimeError, match="boundary"):
            await coordinator.validate(h._unit_context(sequence=2))
        assert transport.infer_calls == 0
        await coordinator.release()
        await plugin.close()

    asyncio.run(scenario())


def test_explicit_named_cameras_are_preserved_with_configured_empty_descriptor():
    """Configurable adapters may declare their channel set in their config."""
    from fastsim.plugins import PluginRuntimeContext, PluginServices
    from fastsim_model_adapter_spi import model_adapter_capability_digest

    async def scenario():
        kernel, events = _Kernel(), _Events()
        pause = _Pause(kernel)
        seen = []
        descriptor = replace(h.adapter_factory().descriptor, required_observation_channels=())
        descriptor = replace(descriptor, capability_digest=model_adapter_capability_digest(descriptor))

        class Adapter(_Adapter):
            @property
            def descriptor(self):
                return descriptor

            def build_request(self, observation, **kwargs):
                seen.append(tuple(sorted(observation.channels)))
                return super().build_request(observation, **kwargs)

        adapter = Adapter(pause)
        transport = _Transport(pause)

        class AdapterFactory:
            @property
            def descriptor(self):
                return descriptor

            def create(self, config):
                del config
                return adapter

        class TransportFactory:
            @property
            def descriptor(self):
                return transport.descriptor

            def create(self, config):
                del config
                return transport

        class Loader(h.ModelComponentLoader):
            def load_adapter(self, reference):
                del reference
                return AdapterFactory()

            def load_transport(self, reference):
                del reference
                return TransportFactory()

        camera_keys = tuple(f"camera.rgb.{name}" for name in ("head", "left_hand", "right_hand"))
        channels = (h._CHANNEL, *camera_keys)
        binding = _binding()
        config = dict(binding.config)
        config["policy"] = h._locked(descriptor, {})
        config["scheduling"] = {**dict(config["scheduling"]), "max_requests": 1}
        config["observations"] = {"mode": "explicit", "channels": {str(i): k for i, k in enumerate(channels)}}
        binding = replace(binding, config=freeze(config))
        original = kernel.context
        sample = original.observation.values[h._CHANNEL]
        values = {h._CHANNEL: sample}
        for key in camera_keys:
            values[key] = replace(
                sample,
                key=h.ObservationKey(key),
                shape=(2, 2, 3),
                dtype="uint8",
                unit="none",
                value=h.np.zeros((2, 2, 3), dtype="uint8"),
            )
        kernel.context = replace(
            original, observation=replace(original.observation, values=values), allowed_channels=channels
        )
        plugin = PausedModelPlugin(binding, loader=Loader())
        context = PluginRuntimeContext(
            original.run_id,
            "a" * 64,
            binding,
            PluginServices(
                {
                    "control": h._ControlService(None),
                    "control.targets": h._Targets(),
                    "physics.pause": pause,
                    "event.publish": events,
                }
            ),
        )
        await plugin.prepare(context)
        await plugin._kernel.close()
        plugin._kernel = kernel
        try:
            await plugin._run()
            assert seen == [tuple(sorted(channels))]
            assert pause.channels == tuple(sorted(channels))
            assert plugin.status.responses == 1
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_reset_discards_response_and_releases_old_lease_before_new_generation():
    async def scenario():
        plugin, kernel, pause, _, _ = _host()

        class ResetTransport(_Transport):
            async def infer(self, request):
                response = await super().infer(request)
                if self.infer_calls == 1:
                    kernel.context = h._unit_context(generation=2)
                return response

        plugin._transport = ResetTransport(pause)
        try:
            await plugin._run()
            assert plugin.status.requests == 3
            assert plugin.status.responses == 2
            assert plugin.status.stale_responses == 1
            assert plugin.status.generation == 2
            assert pause.release_calls == 2
            assert not pause.active
            assert all(candidate.basis.generation == 2 for candidate in kernel.candidates)
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_new_component_compiles_without_modifying_default_manifest(tmp_path):
    import importlib.util

    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.config.codecs import load_config_file
    from fastsim.plan import thaw

    spec = importlib.util.spec_from_file_location("paused_catalog_helpers", Path(__file__).with_name("test_catalog.py"))
    helpers = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helpers)
    registry = ComponentRegistry()
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://test/arm",
            "version": "1.0.0",
            "kind": "robot",
            "capabilities": ["articulation"],
            "requires": [],
            "defaults": {},
            "semantics": {
                "groups": {"arm": ["joint_1"]},
                "joint_units": {"joint_1": "rad"},
                "joints": ["joint_1"],
                "links": ["base_link", "tool0"],
            },
            "config_schema": {},
            "variants": {"*": {}},
        },
        stable=True,
        source="test://robot/arm",
        provider="test",
    )
    helpers._register_test_config_component(
        registry,
        identity="model-adapter://test/joint",
        api_version="fastsim-model-adapter/1",
        entry_point_group="fastsim.model_adapters",
    )
    helpers._register_test_config_component(
        registry,
        identity="model-transport://test/loopback",
        api_version="fastsim-model-transport/1",
        entry_point_group="fastsim.model_transports",
    )
    manifest = Path(__file__).parents[1] / "src/fastsim_plugin_model/catalog/model-paused.yaml"
    registry.register(
        load_config_file(manifest).data, stable=True, source=manifest.as_uri(), provider="fastsim-plugin-model"
    )
    compiler = ConfigCompiler(registry, ResourceResolver(trusted_roots=[tmp_path], cache_dir=tmp_path / "cache"))
    compiled = compiler.compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "native-paused-host-compiler",
            "backend": "mujoco",
            "scenario": {"scene": {"robots": {"arm": {"use": "robot://test/arm"}}}},
            "plugins": {
                "model": {
                    "use": "plugin://fastsim/model-paused@0.1.0",
                    "bindings": {"actor": "arm"},
                    "config": {
                        "policy": {"use": "model-adapter://test/joint", "config": {}},
                        "transport": {"use": "model-transport://test/loopback", "config": {}},
                        "observations": {"mode": "explicit", "channels": {"joints": h._CHANNEL}},
                    },
                }
            },
        }
    )
    effective = thaw(compiled.effective)
    assert effective["plugins"]["model"]["config"]["scheduling"]["mode"] == "sequential"
    plan_plugin = thaw(compiled.execution_plan.plugins["model"])
    assert "physics.pause" in str(plan_plugin)
