"""SceneQuery evidence drives only the source emitter's environment switch."""

import asyncio
from copy import deepcopy
from dataclasses import dataclass, replace
import json
import threading
import time

import pytest

from fastsim.api.scene import (ArticulationDescriptor, ArticulationState, EntityDescriptor, EntityState,
    JointDescriptor, LinkDescriptor, LinkState, Pose, SceneCatalogSnapshot, SceneStateSnapshot, Twist)
from fastsim.plan import freeze
from fastsim.plan.immutable import PortableValueError
from fastsim.plugins import (PluginBinding, PluginContractError, PluginRuntimeContext, PluginServices,
                             PluginStopReason, RuntimePlugin)
from fastsim.runtime import FluidEmitterService, FluidEmitterState, FluidEmitterStatus

from fastsim_plugin_mission._contract import PLUGIN_VERSION
from fastsim_plugin_mission.evaluation.button_fluid_effect import PLUGIN_ID, plugin_factory


ENTITY = "articulations.anonymous_machine"
JOINT = "physical_button_joint"
AUTHORED_JOINT = "arbitrary_switch_axis"
EMITTER = "source_manual_emitter"


class Scene:
    service_id = "fastsim.scene.query@1"

    def __init__(self, *, joint_type="prismatic", unit="m"):
        self.static = SceneCatalogSnapshot("run-effect", "a" * 64, 1, 1, "b" * 64, (
            EntityDescriptor(ENTITY, "machine", "articulation", True, "articulation://test/machine", "1.0.0",
                             link_ids=("button", "housing"), frame_ids=("button_frame", "housing_frame")),
        ), (LinkDescriptor("button", ENTITY, "button", "button_frame", "housing"),
            LinkDescriptor("housing", ENTITY, "housing", "housing_frame")), (
            ArticulationDescriptor(ENTITY, (JointDescriptor(JOINT, AUTHORED_JOINT, "housing", "button",
                joint_type, "housing_frame", (1, 0, 0), unit, -1, 1),)),
        ))
        pose, twist = Pose("world", (0, 0, 0), (0, 0, 0, 1)), Twist("world", (0, 0, 0), (0, 0, 0))
        self.dynamic = SceneStateSnapshot("run-effect", 1, 0, 0., 1, time.monotonic_ns(), 1, 1, "b" * 64, 1,
            (EntityState(ENTITY, pose, twist),), (LinkState("button", pose, twist), LinkState("housing", pose, twist)),
            (ArticulationState(ENTITY, (JOINT,), (0.,), (0.,), (unit,), ("m/s" if unit == "m" else "rad/s",)),), ())
        self.error = None
        self.reads = 0

    def catalog(self):
        return self.static

    def state(self):
        self.reads += 1
        if self.error:
            raise self.error
        return self.dynamic

    def advance(self, position):
        self.dynamic = replace(self.dynamic, sim_tick=self.dynamic.sim_tick + 1,
            sim_time_s=self.dynamic.sim_time_s + 1 / 60, sequence=self.dynamic.sequence + 1,
            captured_monotonic_ns=time.monotonic_ns(),
            articulation_states=(replace(self.dynamic.articulation_states[0], positions=(position,)),))


class Fluid:
    service_id = "fastsim.fluid.emitters@1"

    def __init__(self):
        self.calls = []
        self.fail_enable = False
        self.native_duration_s = 15
        self.state = FluidEmitterState.PAUSED

    def set_enabled(self, emitter_id, enabled):
        self.calls.append((emitter_id, enabled))
        if enabled and self.fail_enable:
            raise RuntimeError("emitter activation unavailable")
        self.state = FluidEmitterState.ACTIVE if enabled else FluidEmitterState.PAUSED
        return dict(emitter_id=emitter_id, enabled=enabled, native_duration_s=self.native_duration_s)

    def status(self, emitter_id):
        return FluidEmitterStatus(emitter_id, "fluids.test", self.state, 1, 0, 0, 100, 0.,
                                  self.state is FluidEmitterState.ACTIVE)

    def stop(self, emitter_id):
        self.calls.append((emitter_id, False))
        self.state = FluidEmitterState.STOPPED
        return self.status(emitter_id)


class Events:
    service_id = "fastsim.event.publish@1"

    def __init__(self):
        self.calls = []
        self.fail_enabled = False

    def publish(self, topic, payload=None):
        if self.fail_enabled and topic.endswith(".enabled"):
            raise RuntimeError("event journal unavailable")
        self.calls.append((topic, deepcopy(payload)))


def setup(tmp_path, *, config=None, scene=None):
    config = dict(dict(entity_id=ENTITY, joint_id=AUTHORED_JOINT, emitter_id=EMITTER,
        press_threshold_m=.0002, output_directory=str(tmp_path), poll_s=.001), **(config or {}))
    binding = PluginBinding(instance="button_environment", component=freeze(dict(identity=PLUGIN_ID,
        version=PLUGIN_VERSION, variant="test", manifest_sha256="d" * 64)), role="data_consumer",
        requirements=freeze({}), bindings=freeze({}), access=freeze(dict(control={}, observe=[], services=[])),
        session=freeze({}), config=freeze(config))
    scene, fluid, events = scene or Scene(), Fluid(), Events()
    context = PluginRuntimeContext("run-effect", "a" * 64, binding, PluginServices({
        "scene.query": scene, "fluid.emitters": fluid, "event.publish": events,
    }))
    return plugin_factory().create(binding), context, scene, fluid, events


def test_configured_physical_displacement_enables_once_and_stop_disables_without_robot_or_scoring_services(tmp_path):
    async def run():
        plugin, context, scene, fluid, events = setup(tmp_path)
        scene.advance(.013)
        await plugin.prepare(context)
        assert fluid.calls == [] and plugin.baseline == .013
        scene.advance(.0131)
        await plugin._sample()
        assert fluid.calls == []
        scene.advance(.0133)
        await plugin._sample()
        assert fluid.calls == [(EMITTER, True)]
        scene.advance(.1)
        await plugin._sample()
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)] and fluid.native_duration_s == 15
        enabled = next(payload for topic, payload in events.calls if topic.endswith(".enabled"))
        assert enabled["run_id"] == "run-effect"
        assert enabled["payload"]["physical_effect"] is True and enabled["payload"]["scoring"] is False
        assert enabled["payload"]["evidence"]["run_id"] == "run-effect"
        assert all(not topic.endswith(".disabled") for topic, _ in events.calls)
        local = [json.loads(line) for line in (tmp_path / "button-fluid-events.jsonl").read_text().splitlines()]
        assert local[-1]["kind"] == "disabled"
        assert json.loads((tmp_path / "button-fluid-status.json").read_text())["emitter_owned"] is False
    asyncio.run(run())


@pytest.mark.parametrize("direction,position,enabled", [
    (None, .0001999, False), (None, .0002, True), (None, .0002001, True), (None, -.0002, False),
    (1, .0002, True), (1, -.001, False), (-1, -.0002, True), (-1, .001, False),
])
def test_explicit_press_threshold_is_directional_inclusive_and_relative_to_baseline(tmp_path, direction, position, enabled):
    async def run():
        plugin, context, scene, fluid, events = setup(tmp_path,
            config={} if direction is None else dict(press_direction=direction))
        await plugin.prepare(context)
        scene.advance(position)
        await plugin._sample()
        assert fluid.calls == ([(EMITTER, True)] if enabled else [])
        if enabled:
            event = next(payload for topic, payload in events.calls if topic.endswith(".enabled"))
            assert event["payload"]["press_direction"] == (1 if direction is None else direction)
            assert event["payload"]["displacement_m"] == pytest.approx(abs(position))
            assert event["payload"]["raw_displacement_m"] == position
        await plugin.stop(PluginStopReason.COMPLETED)
    asyncio.run(run())


@pytest.mark.parametrize("failure", ["wrong_run", "wrong_generation", "missing_joint", "stale", "exception"])
def test_invalid_or_missing_scene_evidence_never_activates_emitter(tmp_path, failure):
    async def run():
        plugin, context, scene, fluid, events = setup(tmp_path)
        await plugin.prepare(context)
        scene.advance(.1)
        if failure == "wrong_run":
            scene.dynamic = replace(scene.dynamic, run_id="another-run")
        elif failure == "wrong_generation":
            scene.dynamic = replace(scene.dynamic, generation=2)
        elif failure == "missing_joint":
            scene.dynamic = replace(scene.dynamic, articulation_states=())
        elif failure == "stale":
            plugin.source._clock_ns = lambda: scene.dynamic.captured_monotonic_ns + 1_000_000_000
        else:
            scene.error = RuntimeError("physical read failed")
        await plugin._sample()
        await plugin.stop(PluginStopReason.FAILED)
        assert fluid.calls == []
        assert any(topic.endswith(".read_error") for topic, _payload in events.calls)
    asyncio.run(run())


@pytest.mark.parametrize("failure", ["missing_joint", "revolute", "wrong_plan"])
def test_prepare_rejects_wrong_catalog_or_nonprismatic_joint(tmp_path, failure):
    async def run():
        scene = Scene(joint_type="revolute", unit="rad") if failure == "revolute" else Scene()
        plugin, context, scene, fluid, _events = setup(tmp_path, scene=scene)
        if failure == "missing_joint":
            plugin.config["joint_id"] = "unknown_joint"
        elif failure == "wrong_plan":
            scene.static = replace(scene.static, plan_digest="c" * 64)
        with pytest.raises(PluginContractError):
            await plugin.prepare(context)
        assert fluid.calls == []
        await plugin.close()
    asyncio.run(run())


@pytest.mark.parametrize("failure", ["activation", "event_publication"])
def test_effect_failure_is_not_retried_and_disables_an_ambiguous_activation(tmp_path, failure):
    async def run():
        plugin, context, scene, fluid, events = setup(tmp_path)
        await plugin.prepare(context)
        fluid.fail_enable = failure == "activation"
        events.fail_enabled = failure == "event_publication"
        scene.advance(.001)
        await plugin._sample()
        await plugin._sample()
        await plugin.stop(PluginStopReason.FAILED)
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        assert plugin.fault is not None
        assert json.loads((tmp_path / "button-fluid-status.json").read_text())["fault"] is not None
    asyncio.run(run())


def test_managed_start_stop_and_factory_implement_runtime_protocol(tmp_path):
    async def run():
        plugin, context, scene, fluid, _events = setup(tmp_path)
        factory = plugin_factory()
        assert factory.descriptor.plugin_id == PLUGIN_ID and factory.descriptor.plugin_version == PLUGIN_VERSION
        assert isinstance(plugin, RuntimePlugin)
        await plugin.prepare(context)
        await plugin.start()
        scene.advance(.001)
        for _ in range(50):
            if fluid.calls:
                break
            await asyncio.sleep(.001)
        assert fluid.calls == [(EMITTER, True)]
        with pytest.raises(PluginContractError):
            await plugin.start()
        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await plugin.close()
        assert plugin.task is None and fluid.calls[-1] == (EMITTER, False)
        wrong = replace(context.binding, component=freeze(dict(context.binding.component, identity="plugin://test/other")))
        with pytest.raises(PluginContractError):
            factory.create(wrong)
    asyncio.run(run())


@pytest.mark.parametrize("field,value", [("press_threshold_m", 0), ("press_threshold_m", -.1),
    ("press_threshold_m", True), ("press_threshold_m", float("nan")), ("poll_s", .2), ("poll_s", True)])
def test_nonphysical_configuration_is_rejected_before_effects(tmp_path, field, value):
    # Construct a valid binding first so the plugin itself validates numbers;
    # deeply immutable bindings intentionally reject NaN even earlier.
    if isinstance(value, float) and value != value:
        with pytest.raises(PortableValueError):
            setup(tmp_path, config={field: value})
    else:
        with pytest.raises(PluginContractError):
            setup(tmp_path, config={field: value})


@pytest.mark.parametrize("direction", [0, 2, -2, True, False, 1., "1", None])
def test_press_direction_accepts_only_exact_integer_signs(tmp_path, direction):
    with pytest.raises(PluginContractError, match="press_direction"):
        setup(tmp_path, config=dict(press_direction=direction))


@pytest.mark.parametrize("terminal_state", [None, FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED])
def test_cleanup_uses_real_public_service_and_native_terminal_idempotence(tmp_path, terminal_state):
    from fastsim.integrations.unirobosim._fluid_emitter import _Emitter, _FluidEmitterRoot
    from fastsim.runtime import FluidEmitterRequest, FluidTrigger, FluidTriggerMode

    async def run():
        root = _FluidEmitterRoot.__new__(_FluidEmitterRoot)
        root._lock = threading.RLock()
        root._replay_schedule = None
        root._reservoirs = {}
        request = FluidEmitterRequest(fluid_id="fluids.test", emitter_id=EMITTER,
            rate_particles_s=60., duration_s=15., enabled=False,
            trigger=FluidTrigger(mode=FluidTriggerMode.MANUAL))
        emitter = _Emitter(request, 1, 0, 0, 900, 60., .01, "duration_reached", enabled=False)
        root._emitters = {EMITTER: emitter}
        stops = []

        def stop(emitter_id):
            stops.append(emitter_id)
            return root._stop(emitter_id)

        service = FluidEmitterService(root._start, stop, root._status, set_enabled=root._set_enabled,
            create_reservoir=root._create_reservoir, reservoir_status=root._reservoir_status,
            set_reservoir_volume=root._set_reservoir_volume)
        plugin, context, scene, _fake_fluid, events = setup(tmp_path)
        context = replace(context, services=PluginServices({
            "scene.query": scene, "fluid.emitters": service, "event.publish": events,
        }))
        await plugin.prepare(context)
        scene.advance(.001)
        await plugin._sample()
        assert service.status(EMITTER).state is FluidEmitterState.ACTIVE
        if terminal_state is not None:
            emitter.state, emitter.flowing = terminal_state, False
            # This is the actual native terminal-state rejection that cleanup
            # must avoid, even when a mutation fence is subsequently active.
            with pytest.raises(RuntimeError, match="cannot be re-enabled"):
                service.set_enabled(EMITTER, False)
            root._replay_schedule = ()
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()
        assert plugin.owned is False and plugin.fault is None
        assert stops == ([] if terminal_state is not None else [EMITTER])
        assert service.status(EMITTER).state is (terminal_state or FluidEmitterState.STOPPED)
        assert emitter.request.duration_s == 15.
        last = json.loads((tmp_path / "button-fluid-status.json").read_text())["last_event"]
        assert last["payload"]["already_terminal"] is (terminal_state is not None)
    asyncio.run(run())


@pytest.mark.parametrize("nested_receipt", [False, True])
def test_native_enum_receipt_passes_real_core_public_event_service_without_stopping_emitter(tmp_path, nested_receipt):
    # Exercise Core's actual event-publish grant and immutable journal rather
    # than the permissive Events fixture, which intentionally accepts Enums.
    from fastsim.api import EventPublishService
    from fastsim.application.services import _EventJournal, _EventPublishGrant, _RevocationToken

    @dataclass(frozen=True)
    class ReceiptEnvelope:
        status: FluidEmitterStatus
        history: tuple

    class NativeReceiptFluid(Fluid):
        def set_enabled(self, emitter_id, enabled):
            super().set_enabled(emitter_id, enabled)
            status = self.status(emitter_id)
            return ReceiptEnvelope(status, ({"states": (status.state,)},)) if nested_receipt else status

    async def run():
        journal = _EventJournal(run_id="run-effect", plan_digest="a" * 64,
                                capacity=32, committed=lambda: None)
        publisher = _EventPublishGrant(journal, _RevocationToken("button_environment"), "button_environment")
        assert isinstance(publisher, EventPublishService)
        # This is the exact native boundary that rejected the old event.
        with pytest.raises(TypeError, match="FluidEmitterState.*not portable"):
            publisher.publish("probe.enum", {"state": FluidEmitterState.ACTIVE})
        plugin, context, scene, _fake, _events = setup(tmp_path)
        fluid = NativeReceiptFluid()
        context = replace(context, services=PluginServices({
            "scene.query": scene, "fluid.emitters": fluid, "event.publish": publisher,
        }))
        await plugin.prepare(context)
        scene.advance(.001)
        await plugin._sample()
        assert plugin.fault is None and plugin.owned is True
        assert fluid.calls == [(EMITTER, True)]
        assert fluid.status(EMITTER).state is FluidEmitterState.ACTIVE
        enabled = next(event for event in journal.events if event.topic.endswith(".enabled"))
        receipt = enabled.payload["payload"]["receipt"]
        status = receipt["status"] if nested_receipt else receipt
        assert type(status["state"]) is str and status["state"] == "active"
        if nested_receipt:
            assert type(receipt["history"][0]["states"][0]) is str
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        local = json.loads((tmp_path / "button-fluid-status.json").read_text())
        assert local["fault"] is None
        assert local["last_event"]["payload"]["receipt"]["state"] == "stopped"

    asyncio.run(run())
