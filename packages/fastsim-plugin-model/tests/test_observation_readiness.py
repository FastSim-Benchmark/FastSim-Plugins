from __future__ import annotations

import asyncio
import importlib.util
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastsim_control_producer import GenerationFence

from fastsim_plugin_model.config import ModelConfigurationError, ModelHostConfig
from fastsim_plugin_model.plugin import ModelObservationTimeout, _GenerationReset

_spec = importlib.util.spec_from_file_location(
    "model_vertical_helpers", Path(__file__).with_name("test_model_host_vertical.py")
)
assert _spec is not None and _spec.loader is not None
h = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(h)


@pytest.mark.parametrize("timeout", [None, 0, -1, True, float("nan"), float("inf"), 3601])
def test_observation_timeout_rejects_invalid_configuration(timeout) -> None:
    config = dict(h._binding("tcp://127.0.0.1:1").config)
    config["scheduling"] = {**config["scheduling"], "observation_timeout_s": timeout}
    with pytest.raises(ModelConfigurationError, match="observation_timeout_s"):
        ModelHostConfig.from_mapping(config)


def test_observation_timeout_defaults_for_existing_locks_and_accepts_override() -> None:
    config = dict(h._binding("tcp://127.0.0.1:1").config)
    assert ModelHostConfig.from_mapping(config).scheduling.observation_timeout_s == 30.0
    config["scheduling"] = {**config["scheduling"], "observation_timeout_s": 60.0}
    assert ModelHostConfig.from_mapping(config).scheduling.observation_timeout_s == 60.0


class _Adapter(h._WrappedAdapter):
    def __init__(self) -> None:
        super().__init__()
        self.build_calls = 0
        self.resets: list[int] = []

    def build_request(self, observation, **kwargs):
        self.build_calls += 1
        return super().build_request(observation, **kwargs)

    def reset(self, *, run_id, generation):
        self.resets.append(generation)
        super().reset(run_id=run_id, generation=generation)


class _Kernel(h._ObserveOnlyKernel):
    def __init__(self, initial, *later) -> None:
        self.fence = GenerationFence()
        update = self.fence.update(initial)
        super().__init__(initial, update.token)
        self.later = list(later)
        self.entered = asyncio.Event()

    async def observe(self):
        self.observe_calls += 1
        self.entered.set()
        if self.later:
            self._context = self.later.pop(0)
        return self._context, self.fence.update(self._context)


def test_configured_required_channel_reaches_adapter_without_static_channel_names() -> None:
    async def scenario():
        class ConfiguredAdapter(_Adapter):
            @property
            def descriptor(self):
                return replace(super().descriptor, required_observation_channels=())

            def build_request(self, observation, **kwargs):
                assert tuple(observation.channels) == (h._CHANNEL,)
                return super().build_request(observation, **kwargs)

        adapter, transport = ConfiguredAdapter(), h._ValidReferenceTransport()
        plugin, context, token = h._unit_plugin(adapter, transport)
        plugin._config = replace(
            plugin._config,
            policy=replace(plugin._config.policy, config={"required_channels": [h._CHANNEL]}),
        )
        try:
            cycle = await plugin._infer(context, token)
            assert cycle.basis is context
            assert adapter.build_calls == transport.infer_calls == 1
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("channels", [["ungranted.channel"], [h._CHANNEL, h._CHANNEL], "not-a-list", [1]])
def test_configured_channels_must_be_unique_strings_within_host_authorization(channels) -> None:
    async def scenario():
        from fastsim.plugins import PluginContractError

        adapter = h._TrackedAdapter()

        class Loader(h._DirectLoader):
            def load_adapter(self, reference):
                return h._TrackedAdapterFactory(adapter)

        binding = h._binding("tcp://127.0.0.1:1")
        plugin = h.ModelPlugin(binding, loader=Loader())
        plugin._config = replace(
            plugin._config,
            policy=replace(plugin._config.policy, config={"required_channels": channels}),
        )
        context = h.PluginRuntimeContext("run-model", "a" * 64, binding, h.PluginServices())
        try:
            with pytest.raises(PluginContractError, match="Configured adapter channels"):
                await plugin.prepare(context)
            assert adapter.closed
            assert plugin.status.submitted_chunks == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


def _not_ready(context, state):
    sample = context.observation.values[h._CHANNEL]
    values = (
        {}
        if state == "absent"
        else {
            h._CHANNEL: replace(
                sample,
                value=None if state == "empty" else sample.value,
                freshness=h.Freshness.FRESH if state == "empty" else h.Freshness(state),
            )
        }
    )
    return replace(context, observation=replace(context.observation, values=values))


@pytest.mark.parametrize("state", ["absent", "empty", "missing", "stale"])
def test_waits_for_required_values_and_preserves_new_basis_token(state) -> None:
    async def scenario():
        adapter, transport = _Adapter(), h._ValidReferenceTransport()
        plugin, initial, _ = h._unit_plugin(adapter, transport)
        initial = _not_ready(initial, state)
        ready = h._unit_context(sequence=2)
        kernel = _Kernel(initial, initial, ready)
        plugin._kernel = kernel
        token = kernel.fence.update(initial).token
        try:
            cycle = await plugin._infer(initial, token)
            assert not isinstance(cycle, _GenerationReset)
            assert cycle.basis is ready
            assert cycle.generation_token.observation_id == ready.observation_ref.observation_id
            assert cycle.generation_token != token
            kernel.fence.require_current(cycle.generation_token)
            assert adapter.build_calls == transport.infer_calls == plugin.status.requests == 1
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_provider_error_is_not_retried_or_hidden_by_other_missing_channels() -> None:
    async def scenario():
        class ErrorAdapter(_Adapter):
            @property
            def descriptor(self):
                return replace(super().descriptor, required_observation_channels=("absent", h._CHANNEL))

        adapter, transport = ErrorAdapter(), h._CountingTransport()
        plugin, context, token = h._unit_plugin(adapter, transport)
        context = _not_ready(context, "error")
        try:
            with pytest.raises(ValueError, match=r"provider failed: robot\.joint_position"):
                await plugin._infer(context, token)
            assert plugin._kernel.observe_calls == 0
            assert adapter.build_calls == transport.infer_calls == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_optional_absence_does_not_wait_and_fresh_age_is_preserved() -> None:
    async def scenario():
        plugin, context, token = h._unit_plugin(_Adapter(), h._ValidReferenceTransport())
        sample = replace(context.observation.values[h._CHANNEL], age_ticks=1)
        context = replace(context, observation=replace(context.observation, values={h._CHANNEL: sample}))
        plugin._optional_observation_channels = ("optional.camera",)
        try:
            cycle = await plugin._infer(context, token)
            assert cycle.basis is context
            assert cycle.basis.observation.values[h._CHANNEL].age_ticks == 1
            assert plugin._kernel.observe_calls == 2  # response/decode fences only
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("blocked_observe", [False, True])
def test_readiness_timeout_is_bounded_and_never_sends_a_request(blocked_observe) -> None:
    async def scenario():
        adapter, transport = _Adapter(), h._CountingTransport()
        plugin, context, token = h._unit_plugin(adapter, transport)
        context = _not_ready(context, "absent")
        cancelled = asyncio.Event()

        class Kernel(_Kernel):
            async def observe(self):
                if not blocked_observe:
                    return await super().observe()
                try:
                    await asyncio.Event().wait()
                finally:
                    cancelled.set()

        plugin._kernel = Kernel(context)
        plugin._config = replace(
            plugin._config, scheduling=replace(plugin._config.scheduling, observation_timeout_s=0.01)
        )
        try:
            with pytest.raises(ModelObservationTimeout, match=r"robot\.joint_position=absent"):
                await asyncio.wait_for(plugin._infer(context, token), 0.5)
            assert adapter.build_calls == transport.infer_calls == plugin.status.requests == 0
            assert not blocked_observe or cancelled.is_set()
            assert plugin.status.active_orphaned_tasks == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("mode", ["sequential", "receding_horizon"])
def test_reset_during_readiness_reinitializes_adapter_before_inference(mode) -> None:
    async def scenario():
        class Reached(RuntimeError):
            pass

        class Transport(h._CountingTransport):
            async def infer(self, request):
                self.infer_calls += 1
                assert request.generation == 2
                assert adapter.resets[-1] == 2
                raise Reached

        adapter, transport = _Adapter(), Transport()
        plugin, context, _ = h._unit_plugin(adapter, transport)
        initial = _not_ready(context, "absent")
        reset = _not_ready(h._unit_context(generation=2, sequence=1), "missing")
        ready = h._unit_context(generation=2, sequence=2)
        plugin._kernel = _Kernel(initial, initial, reset, ready)
        plugin._config = replace(plugin._config, scheduling=replace(plugin._config.scheduling, mode=mode))
        try:
            with pytest.raises(Reached):
                await plugin._run()
            assert adapter.resets == [1, 1, 2]
            assert transport.infer_calls == adapter.build_calls == 1
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_stop_cancels_an_outstanding_readiness_observe() -> None:
    async def scenario():
        adapter, transport = _Adapter(), h._CountingTransport()
        plugin, context, token = h._unit_plugin(adapter, transport)
        context = _not_ready(context, "absent")
        entered, cancelled = asyncio.Event(), asyncio.Event()

        class Kernel(_Kernel):
            async def observe(self):
                entered.set()
                try:
                    await asyncio.Event().wait()
                finally:
                    cancelled.set()

        plugin._kernel = Kernel(context)
        plugin._worker = plugin._create_owned_task(plugin._infer(context, token), name="readiness-test")
        try:
            await asyncio.wait_for(entered.wait(), 0.5)
            await asyncio.wait_for(plugin.stop(h.PluginStopReason.RUNTIME_STOPPED), 0.5)
            assert cancelled.is_set()
            assert adapter.build_calls == transport.infer_calls == 0
            assert plugin.status.active_orphaned_tasks == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_late_ready_snapshot_cannot_bypass_deadline_when_event_loop_was_blocked() -> None:
    async def scenario():
        adapter, transport = _Adapter(), h._CountingTransport()
        plugin, ready, token = h._unit_plugin(adapter, transport)
        initial = _not_ready(ready, "absent")

        class Kernel(_Kernel):
            async def observe(self):
                time.sleep(0.02)  # deliberately block the loop past its timer
                return ready, self.fence.update(ready)

        plugin._kernel = Kernel(initial)
        plugin._config = replace(
            plugin._config, scheduling=replace(plugin._config.scheduling, observation_timeout_s=0.005)
        )
        try:
            with pytest.raises(ModelObservationTimeout):
                await plugin._infer(initial, token)
            assert adapter.build_calls == transport.infer_calls == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


class _Factory:
    def __init__(self, component):
        self.component = component
        self.descriptor = component.descriptor

    def create(self, config):
        return self.component


class _Loader(h.ModelComponentLoader):
    def __init__(self, adapter, transport):
        self.adapter, self.transport = adapter, transport

    def load_adapter(self, reference):
        return _Factory(self.adapter)

    def load_transport(self, reference):
        return _Factory(self.transport)


@pytest.mark.parametrize("mode", ["sequential", "receding_horizon"])
def test_real_core_sparse_startup_and_later_cycle_submit_complete_basis(mode) -> None:
    async def scenario():
        backend = h._Backend()
        holder = {}
        executor = h.ControlChunkExecutor(
            "run-model",
            controller_registry=h.default_passthrough_registry(),
            dependency_provider=h._DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = h.RuntimeKernel(
            SimpleNamespace(runtime={"seed": 7, "physics_hz": 60.0, "sensor_hz": {h._CHANNEL: 20.0}}),
            backend,
            run_id="run-model",
            authority_participants=(h.ControlAuthorityDriver(executor, h._Actuation(backend)).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            h.BackendObservationProvider(
                h.ObservationDescriptor(
                    key=h.ObservationKey(h._CHANNEL),
                    entity_id=h.EntityId("robots.droid"),
                    schema="joint.position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.joint-state",
                    provider_version="1",
                )
            )
        )
        plugin = None
        try:
            executor.request_start().result(2)
            runtime.prepare(timeout=2)
            runtime.start(timeout=2)
            runtime.pause(timeout=2)
            runtime.reset(timeout=2)
            runtime.single_step(timeout=2)  # tick 1: no required channel
            root = (
                h.ControlService(executor)
                .bind_session_factory(
                    h.SessionPolicy(
                        principal_id="plugin:model",
                        source_id="model",
                        allowed_resources=h.ResourceSet((h._ARM,)),
                        observation_channels=(h._CHANNEL,),
                        precedence_tier=0,
                        may_preempt=True,
                        max_observation_age_sim_s=0.25,
                    )
                )
                .open_session()
            )
            observed_ticks = []

            class Session(h._AsyncSession):
                async def observe(self, timeout=None):
                    context = await super().observe(timeout)
                    observed_ticks.append(context.observation.sim_tick)
                    return context

            adapter, transport = _Adapter(), h._ValidReferenceTransport()
            binding = h._binding("tcp://127.0.0.1:1", mode=mode, max_requests=2)
            plugin = h.ModelPlugin(binding, loader=_Loader(adapter, transport))
            plugin._config = replace(
                plugin._config, scheduling=replace(plugin._config.scheduling, trigger_after_applied_frames=1)
            )
            await plugin.prepare(
                h.PluginRuntimeContext(
                    "run-model",
                    "b" * 64,
                    binding,
                    h.PluginServices({"control": h._ControlService(Session(root)), "control.targets": h._Targets()}),
                )
            )
            await plugin.start()
            await h._until(lambda: observed_ticks.count(1) >= 2)
            assert transport.infer_calls == 0 and not plugin._worker.done()
            runtime.single_step(timeout=2)
            await h._until(lambda: 2 in observed_ticks)
            assert transport.infer_calls == 0
            runtime.single_step(timeout=2)  # tick 3 is ready
            await h._until(lambda: plugin.status.admitted_chunks == 1)
            # First frame is tick 4; sequential finishes its 40th frame at tick 43.
            later_tick = 43 if mode == "sequential" else 4
            while backend.tick < later_tick:
                runtime.single_step(timeout=2)
            await h._until(lambda: observed_ticks.count(later_tick) >= 2)
            assert transport.infer_calls == 1 and not plugin._worker.done()
            while backend.tick % 3:
                runtime.single_step(timeout=2)
            if mode == "receding_horizon":
                await h._until(lambda: plugin.status.responses == 2)
                await h._wait_chunk_admitted(Session(root), "response-model-g2-r2")
                runtime.single_step(timeout=2)  # apply replacement at its authority boundary
            await h._until(lambda: plugin.status.admitted_chunks == 2)
            assert transport.infer_calls == adapter.build_calls == 2
            for _ in range(40):
                runtime.single_step(timeout=2)
            await plugin.wait_finished(2)
            assert plugin.status.last_error_code is None
            assert plugin.status.rejected_chunks == 0
            assert plugin.status.responses == 2
        finally:
            if plugin:
                await plugin.stop(h.PluginStopReason.RUNTIME_STOPPED)
                await plugin.close()
            runtime.close(timeout=2)
            executor.request_close().result(2)

    asyncio.run(scenario())
