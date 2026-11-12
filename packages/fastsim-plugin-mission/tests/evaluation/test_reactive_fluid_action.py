"""Native emission lifetime remains busy; trigger edges never become a queue."""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginServices
from fastsim.runtime import FluidEmitterState, FluidEmitterStatus
from tests.evaluation.test_reactive_conditions import compare, state
from tests.evaluation.test_reactive_execution import idle, spin_until

from fastsim_plugin_mission.reactive import ExecutionPolicy, Reaction, ReactiveRuntime, compile_condition
from fastsim_plugin_mission.reactive.fluid_action import emission_template, fluid_emission_adapter


class Emitters:
    service_id = "fastsim.fluid.emitters@1"

    def __init__(self):
        self.requests = []
        self.states = {}
        self.fail_after_start = False

    def start(self, request):
        assert request.emitter_id not in self.states
        self.requests.append(request)
        self.states[request.emitter_id] = FluidEmitterStatus(
            request.emitter_id, request.fluid_id, FluidEmitterState.ACTIVE, 1, 0, 0, 100, 0.0, True
        )
        if self.fail_after_start:
            raise RuntimeError("ambiguous native start")
        return self.states[request.emitter_id]

    def status(self, emitter_id):
        return self.states[emitter_id]

    def stop(self, emitter_id):
        self.states[emitter_id] = replace(self.states[emitter_id], state=FluidEmitterState.STOPPED, flowing=False)
        return self.states[emitter_id]

    def complete(self, emitter_id):
        self.states[emitter_id] = replace(
            self.states[emitter_id],
            state=FluidEmitterState.COMPLETED,
            flowing=False,
            emitted_volume_ml=75.0,
            stop_reason="duration_reached",
        )


def adapter(service):
    return fluid_emission_adapter(
        dict(
            kind="fluid_emission",
            resource_id="outlet",
            poll_s=0.001,
            request=dict(
                fluid_id="fluids.test",
                flow_rate_ml_s=5.0,
                duration_s=15.0,
                speed_m_s=0.25,
                attachment=dict(parent="machine", link_name="outlet", position_m=[0, 0, 0], direction_local=[0, 0, -1]),
            ),
        ),
        SimpleNamespace(
            binding=SimpleNamespace(instance="environment"), services=PluginServices({"fluid.emitters": service})
        ),
    )


@pytest.mark.parametrize("tick_stride", (1, 2))
def test_repeated_press_while_busy_is_rejected_never_replayed_and_release_rearms(tick_stride):
    async def run():
        def sample(tick, value):
            return state(tick * tick_stride, value)

        service, events = Emitters(), []
        c = compile_condition(dict(kind="hysteresis", enter=compare(1), leave=compare(0.2, operator="lte")))
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "button",
                    c,
                    adapter(service),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None, busy="reject"),
                ),
            ),
            notify=lambda *e: events.append(e),
            max_sample_gap_s=0.1 if tick_stride == 2 else None,
        )
        runtime.feed(sample(0, 0))
        runtime.feed(sample(1, 2))
        await spin_until(lambda: len(service.requests) == 1)
        first = service.requests[0].emitter_id
        assert runtime.dispatcher.active
        runtime.feed(sample(2, 2))  # held, no event
        runtime.feed(sample(3, 0))  # release
        assert service.status(first).state is FluidEmitterState.ACTIVE
        runtime.feed(sample(4, 2))  # second press while active is explicitly busy
        assert not runtime.dispatcher.pending
        assert any(e[0] == "event_rejected" and e[2]["reason"] == "busy" for e in events)
        assert len(service.requests) == 1
        assert service.status(first).state is FluidEmitterState.ACTIVE
        runtime.invalidate()  # temporary measurement loss cannot interrupt an unguarded emission
        assert service.status(first).state is FluidEmitterState.ACTIVE
        service.complete(first)
        await asyncio.sleep(0.003)
        await idle(runtime.dispatcher)
        runtime.feed(sample(5, 2))  # still held after completion: no deferred start
        await asyncio.sleep(0)
        assert len(service.requests) == 1
        runtime.feed(sample(6, 0))
        runtime.feed(sample(7, 2))
        await spin_until(lambda: len(service.requests) == 2)
        assert service.requests[1].emitter_id != first
        assert service.requests[1].duration_s == 15.0
        service.complete(service.requests[1].emitter_id)
        await asyncio.sleep(0.003)
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.stats["button"]["completed"] == 2
        assert runtime.dispatcher.stats["button"]["rejected"] == 1
        await runtime.close()

    asyncio.run(run())


def test_cancellation_stops_only_owned_native_emitter():
    async def run():
        service = Emitters()
        runtime = ReactiveRuntime((Reaction("button", lambda _: True, adapter(service)),))
        runtime.feed(state(0))
        await spin_until(lambda: bool(service.requests))
        emitter = service.requests[0].emitter_id
        await runtime.close()
        assert service.status(emitter).state is FluidEmitterState.STOPPED

    asyncio.run(run())


def test_ambiguous_start_is_cleaned_up_without_retry():
    async def run():
        service = Emitters()
        service.fail_after_start = True
        runtime = ReactiveRuntime((Reaction("button", lambda _: True, adapter(service)),))
        runtime.feed(state(0))
        await idle(runtime.dispatcher)
        assert len(service.requests) == 1
        assert service.status(service.requests[0].emitter_id).state is FluidEmitterState.STOPPED
        assert runtime.faults
        await runtime.close()

    asyncio.run(run())


@pytest.mark.parametrize("changes", [dict(duration_s=None), dict(enabled=True), dict(emitter_id="bypass")])
def test_unbounded_or_external_activation_fields_are_rejected(changes):
    with pytest.raises((ValueError, TypeError)):
        emission_template(dict(fluid_id="fluids.test", flow_rate_ml_s=5, duration_s=15, **{}) | changes)


def test_direct_fluid_adapter_requires_host_timing_for_delayed_configuration():
    from fastsim_plugin_mission.reactive.fluid_action import fluid_emission_adapter

    with pytest.raises(ValueError, match="reactive host or delayed_adapter"):
        fluid_emission_adapter(
            dict(
                kind="fluid_emission",
                resource_id="outlet",
                delay_simulation_s=3.3,
                request=dict(fluid_id="fluids.test", flow_rate_ml_s=5, duration_s=15),
            ),
            SimpleNamespace(),
        )


@pytest.mark.parametrize("reason", ["particle_pool_exhausted", "reservoir_empty"])
def test_capacity_exhaustion_is_not_reported_as_a_completed_full_emission(reason):
    async def run():
        service = Emitters()
        runtime = ReactiveRuntime((Reaction("button", lambda _: True, adapter(service)),))
        runtime.feed(state(0))
        await spin_until(lambda: bool(service.requests))
        emitter = service.requests[0].emitter_id
        service.states[emitter] = replace(
            service.states[emitter], state=FluidEmitterState.COMPLETED, flowing=False, stop_reason=reason
        )
        await asyncio.sleep(0.003)
        await idle(runtime.dispatcher)
        assert "button" in runtime.faults
        assert runtime.dispatcher.stats["button"]["failed"] == 1
        assert runtime.dispatcher.stats["button"]["completed"] == 0
        await runtime.close()

    asyncio.run(run())
