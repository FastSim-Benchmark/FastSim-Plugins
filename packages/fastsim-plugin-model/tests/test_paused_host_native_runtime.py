"""Real CPU Runtime + ServiceBroker + producer kit + optional paused Host."""

from __future__ import annotations

import asyncio
import importlib.util
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastsim.application.services import ServiceBroker
from fastsim.control import (
    ControlAuthorityDriver,
    ControlChunkExecutor,
    ControlService,
    ResourceCapability,
    default_passthrough_registry,
)
from fastsim.plan import ExecutionPlan, FrozenDict, ResolvedComponent, ScenarioPlan, content_digest, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginStopReason
from fastsim.runtime import (
    BackendObservationProvider,
    EntityId,
    ObservationDescriptor,
    ObservationKey,
    RuntimeKernel,
    RuntimeOptions,
    RuntimeService,
    RuntimeState,
)

from fastsim_plugin_model.paused_plugin import PausedModelPlugin

_spec = importlib.util.spec_from_file_location("paused_native_helpers", Path(__file__).with_name("test_paused_host.py"))
assert _spec is not None and _spec.loader is not None
h = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(h)
v = h.h


def _plan():
    binding = h._binding(inference_timeout_s=1.0)
    services = ["control", "control.targets", "physics.pause", "event.publish"]
    requirements = {
        "artifacts": {},
        "control_groups": {"robot": ["arm"]},
        "observation_channels": [v._CHANNEL],
        "services": services,
    }
    binding = replace(
        binding,
        requirements=freeze(requirements),
        access=freeze(
            {
                "control": {"robot": ["arm"]},
                "observe": [v._CHANNEL],
                "services": services,
            }
        ),
    )
    blocks = {
        key: getattr(binding, key)
        for key in ("component", "role", "requirements", "bindings", "access", "session", "config")
    }
    scene = {"schema": "fastsim-scenario-plan/1", "scene": {}, "behavior": None, "evaluation": None}
    scenario = ScenarioPlan(
        "fastsim-scenario-plan/1",
        FrozenDict({"kind": "inline", "authoring_path": "scenario"}),
        FrozenDict(),
        None,
        None,
        content_digest(scene),
    )
    component = ResolvedComponent(
        requested="plugin://fastsim/model-paused@0.1.0",
        identity="plugin://fastsim/model-paused",
        version="0.1.0",
        kind="plugin",
        manifest_sha256="a" * 64,
        manifest_source="test://native-host",
        variant="default",
        capabilities=("plugin.control_producer",),
        requires=(),
        semantics=freeze({"plugin": {}}),
        defaults=FrozenDict(),
        config_schema=FrozenDict(),
        resources=(),
    )
    plan = ExecutionPlan(
        schema="fastsim-execution-plan/2",
        name="native-host-cpu",
        backend="oracle",
        runtime=freeze({"physics_hz": 60.0, "seed": 7}),
        scenario=scenario,
        entities=FrozenDict(),
        control=freeze({"default_robot": None, "precedence": ["model"]}),
        plugins=freeze({"model": blocks}),
        components=(component,),
        provenance=FrozenDict(),
        authoring_sha256="b" * 64,
        effective_sha256="c" * 64,
        digest="d" * 64,
    )
    return plan, PluginBinding.from_plan(plan, "model")


class _Capabilities:
    def resolve(self, resource):
        assert resource == v._ARM
        names = tuple(f"joint{index}" for index in range(1, 8))
        return ResourceCapability(
            resource,
            frozenset({"joint.position@1"}),
            frozenset({"joint.passthrough@1"}),
            max_command_rate_hz=60.0,
            axis_units={"joint.position@1": {name: frozenset({"rad"}) for name in names}},
            ordered_axes={"joint.position@1": names},
        )


class _NativeTransport(v._ValidReferenceTransport):
    def __init__(self, runtime):
        super().__init__(delay_s=0.03)
        self.runtime = runtime
        self.observed = []

    async def infer(self, request):
        assert self.runtime.state is RuntimeState.PAUSED
        before = self.runtime.snapshot
        response = await super().infer(request)
        after = self.runtime.snapshot
        assert before.tick == after.tick
        assert before.sim_time_seconds == after.sim_time_seconds
        self.observed.append((before.tick, after.tick))
        return response


class _Loader(v.ModelComponentLoader):
    def __init__(self, runtime):
        self.transport = _NativeTransport(runtime)

    def load_adapter(self, reference):
        del reference
        return v.adapter_factory()

    def load_transport(self, reference):
        del reference
        delegate = self.transport

        class Factory:
            @property
            def descriptor(self):
                return delegate.descriptor

            def create(self, config):
                del config
                return delegate

        return Factory()


@pytest.mark.parametrize("sensor_hz", [60.0, 20.0])
def test_real_native_pause_grant_and_host_execute_two_chunks_without_tick_drift(sensor_hz):
    async def scenario():
        plan, binding = _plan()
        backend = v._Backend()
        actuation = v._Actuation(backend)
        holder = {}
        executor = ControlChunkExecutor(
            "run-model",
            controller_registry=default_passthrough_registry(),
            dependency_provider=v._DependencyProvider(),
            capability_provider=_Capabilities(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 7, "physics_hz": 60.0, "sensor_hz": {v._CHANNEL: sensor_hz}}),
            backend,
            run_id="run-model",
            options=RuntimeOptions(step_pacing_seconds=0.001),
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(v._CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="joint.position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="cpu.joints",
                    provider_version="1",
                )
            )
        )
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        broker = ServiceBroker(plan, RuntimeService(runtime), ControlService(executor))
        loader = _Loader(runtime)
        plugin = PausedModelPlugin(binding, loader=loader)
        try:
            context = PluginRuntimeContext("run-model", plan.digest, binding, broker.grant(binding))
            await plugin.prepare(context)
            runtime.start(timeout=1.0)
            await plugin.start()
            await plugin.wait_finished(3.0)
            assert plugin.status.responses == plugin.status.completed_chunks == 2
            assert len(actuation.applied) == 80
            assert len(loader.transport.observed) == 2
            assert all(before == after for before, after in loader.transport.observed)
            assert plugin.pause_status.executions == 2
            assert plugin.pause_status.alignments == 2
            if sensor_hz == 20.0:
                assert plugin.pause_status.alignment_steps > 0
            assert plugin.pause_status.releases == 1
            assert not plugin.pause_status.active
            assert runtime.state is RuntimeState.RUNNING
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            with suppress(Exception):
                await plugin.close()
            await broker.close()
            runtime.close(timeout=1.0)

    asyncio.run(scenario())
