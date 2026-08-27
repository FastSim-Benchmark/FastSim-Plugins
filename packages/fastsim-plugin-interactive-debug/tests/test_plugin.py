from __future__ import annotations

import asyncio

import pytest
from fastsim.api.scene import SceneQuery
from fastsim.plugins import PluginRuntimeContext, PluginServices, PluginStopReason

from _fixtures import binding, config, service_catalog
from fastsim_plugin_interactive_debug.errors import (
    DebugActionRejectedError,
    DebugCapabilityUnavailableError,
)
from fastsim_plugin_interactive_debug.plugin import InteractiveDebugPlugin


class CountingServices(PluginServices):
    def __init__(self) -> None:
        super().__init__()
        self.lookups: list[str] = []

    def require(self, name: str):
        self.lookups.append(name)
        return super().require(name)


def test_disabled_path_has_zero_activation() -> None:
    async def exercise() -> None:
        value = config(enabled=False)
        plugin_binding = binding(value)
        services = CountingServices()
        context = PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services)
        plugin = InteractiveDebugPlugin(plugin_binding)

        await plugin.prepare(context)
        await plugin.start()
        assert services.lookups == []
        assert plugin.status.enabled is False
        assert plugin.status.monitoring is False
        assert plugin.event_history == ()
        assert plugin.state_history == ()

        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await plugin.close()
        assert services.lookups == []

    asyncio.run(exercise())


def test_enabled_observer_collects_bounded_histories_and_notify_breakpoint() -> None:
    async def exercise() -> None:
        value = config(
            enabled=True,
            events=2,
            states=2,
            hits=2,
            watches={"joint": {"path": "/scene/entities/robot/articulation/state/positions/0"}},
            breakpoints={
                "at_zero": {
                    "watch": "joint",
                    "operator": "ge",
                    "expected": 0.0,
                    "action": "notify",
                    "enabled": True,
                }
            },
        )
        plugin_binding = binding(value)
        services, _, lifecycle, events, publisher, scene = service_catalog()
        plugin = InteractiveDebugPlugin(plugin_binding)
        await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))

        assert plugin.status.breakpoint_hits[0].name == "at_zero"
        assert publisher.events[0][0] == "breakpoint.hit"
        assert plugin.inspect_robot("robot").articulation is not None
        assert plugin.inspect_articulation("door").kind == "articulation"
        assert plugin.inspect_object("box").kind == "object"

        await plugin.start()
        await lifecycle.subscription.queue.put({"state": "running", "generation": 1, "tick": 1})
        await events.subscription.queue.put({"instance": "other", "sequence": 1, "topic": "ready"})
        scene.tick = 1
        scene.position = 0.5
        await scene.subscription.queue.put({"generation": 1, "sim_tick": 1, "kind": "state"})
        await asyncio.sleep(0)
        await asyncio.sleep(0)

        assert len(plugin.event_history) == 2
        assert len(plugin.state_history) == 2
        assert plugin.status.tick == 1
        assert plugin.status.monitoring

        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        assert lifecycle.subscription.closed
        assert events.subscription.closed
        assert scene.subscription.closed
        assert not plugin.status.monitoring
        await plugin.close()

    asyncio.run(exercise())


def test_managed_breakpoint_pause_is_rejected_before_subscription_activation() -> None:
    async def exercise() -> None:
        value = config(
            enabled=True,
            watches={"tick": {"path": "/scene/tick"}},
            breakpoints={
                "pause": {
                    "watch": "tick",
                    "operator": "ge",
                    "expected": 1,
                    "action": "pause",
                    "enabled": True,
                }
            },
        )
        plugin_binding = binding(value)
        services, *_ = service_catalog()
        plugin = InteractiveDebugPlugin(plugin_binding)
        with pytest.raises(DebugCapabilityUnavailableError) as caught:
            await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))
        assert caught.value.capability == "runtime.pause"

    asyncio.run(exercise())


def test_managed_actions_fail_explicitly_but_coordinated_stop_is_supported() -> None:
    async def exercise() -> None:
        value = config(enabled=True, plugin_events=False, scene=False)
        plugin_binding = binding(value)
        services, _, lifecycle, *_ = service_catalog()
        plugin = InteractiveDebugPlugin(plugin_binding)
        await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))
        await plugin.start()

        for operation, capability in (
            (plugin.pause, "runtime.pause"),
            (plugin.resume, "runtime.resume"),
            (plugin.single_step, "runtime.single_step"),
            (plugin.reset, "runtime.reset"),
            (lambda: plugin.request_screenshot("camera"), "simulation.camera_rgb"),
        ):
            with pytest.raises(DebugCapabilityUnavailableError) as caught:
                await operation()
            assert caught.value.capability == capability

        with pytest.raises(DebugActionRejectedError, match="confirm=True"):
            plugin.request_run_stop()
        receipt = plugin.request_run_stop(confirm=True)
        assert receipt.won is True
        assert len(lifecycle.requests) == 1

        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()

    asyncio.run(exercise())


def test_missing_optional_service_is_a_stable_capability_error() -> None:
    async def exercise() -> None:
        value = config(enabled=True)
        plugin_binding = binding(value)
        plugin = InteractiveDebugPlugin(plugin_binding)
        with pytest.raises(DebugCapabilityUnavailableError) as caught:
            await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, PluginServices()))
        assert caught.value.code == "CAPABILITY_UNAVAILABLE"
        assert caught.value.capability == "run.info"

    asyncio.run(exercise())


def test_entity_watch_uses_selective_query_and_reuses_generation_catalog() -> None:
    async def exercise() -> None:
        value = config(
            enabled=True,
            scene=False,
            lifecycle=False,
            plugin_events=False,
            watches={"joint": {"path": "/scene/entities/robot/articulation/state/positions/0"}},
        )
        plugin_binding = binding(value)
        services, *_, scene = service_catalog()
        plugin = InteractiveDebugPlugin(plugin_binding)
        await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))

        query = scene.subscription_query
        assert type(query) is SceneQuery
        assert query.entity_ids == ("robot",)
        assert scene.catalog_calls == 1
        assert scene.state_calls == 1

        await plugin.start()
        scene.tick = 1
        scene.position = 0.5
        await scene.subscription.queue.put(
            {"run_id": "run-1", "generation": 1, "sim_tick": 1, "sim_time_s": 0.01, "kind": "state"}
        )
        await asyncio.sleep(0)
        await asyncio.sleep(0)

        assert scene.catalog_calls == 1
        assert scene.state_calls == 2
        assert plugin.status.watches[0].value == 0.5

        scene.catalog_revision = 2
        scene.catalog_digest = "d" * 64
        scene.tick = 2
        await scene.subscription.queue.put(
            {"run_id": "run-1", "generation": 1, "sim_tick": 2, "sim_time_s": 0.02, "kind": "structural"}
        )
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert scene.catalog_calls == 2
        assert scene.state_calls == 3
        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await plugin.close()

    asyncio.run(exercise())


def test_stamp_only_watch_uses_delta_envelope_without_catalog_or_repeat_query() -> None:
    async def exercise() -> None:
        value = config(
            enabled=True,
            scene=False,
            lifecycle=False,
            plugin_events=False,
            watches={"tick": {"path": "/scene/tick"}},
        )
        plugin_binding = binding(value)
        services, *_, scene = service_catalog()
        plugin = InteractiveDebugPlugin(plugin_binding)
        await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))

        query = scene.subscription_query
        assert type(query) is SceneQuery
        assert query.kinds == ("fastsim_debug_metadata_only",)
        assert scene.catalog_calls == 0
        assert scene.state_calls == 1

        await plugin.start()
        await scene.subscription.queue.put(
            {"run_id": "run-1", "generation": 1, "sim_tick": 7, "sim_time_s": 0.07, "kind": "state"}
        )
        await asyncio.sleep(0)
        await asyncio.sleep(0)

        assert scene.catalog_calls == 0
        assert scene.state_calls == 1
        assert plugin.status.watches[0].value == 7
        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await plugin.close()

    asyncio.run(exercise())
