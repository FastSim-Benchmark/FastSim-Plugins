from __future__ import annotations

import asyncio

from conftest import FakeFastSimServer

from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig
from fastsim_plugin_tui.telemetry import TelemetryService


async def test_no_requests_before_start_and_clean_shutdown(fake_server: FakeFastSimServer) -> None:
    client = FastSimHttpClient(
        ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll"),
        transport=fake_server.transport,
    )
    service = TelemetryService(client)
    await asyncio.sleep(0)
    assert fake_server.requests == []
    await service.start()
    snapshot = await service.wait_for_update(service.latest.sequence, timeout=1.0)
    assert snapshot.connected is True
    assert snapshot.lifecycle_state == "running"
    assert snapshot.tick is not None
    assert snapshot.slot_generation == 4
    assert snapshot.scene_catalog == {}
    await service.set_view("scene")
    snapshot = await service.wait_for_update(snapshot.sequence, timeout=1.0)
    assert "sensors.front" in repr(snapshot.scene_catalog)
    await service.set_view("plugins")
    snapshot = await service.wait_for_update(snapshot.sequence, timeout=1.0)
    assert snapshot.events[0]["topic"] == "record.ready"
    await service.stop()
    assert service.running is False
    assert client.closed is True
    assert client.stats.in_flight == 0
    await asyncio.sleep(0)
    assert not any(task.get_name() == "fastsim-tui-telemetry" for task in asyncio.all_tasks())


async def test_latest_wins_refreshes_without_queue_growth(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    service = TelemetryService(FastSimHttpClient(config, transport=fake_server.transport))
    await service.start()
    first = await service.wait_for_update(service.latest.sequence, timeout=1.0)
    for _ in range(100):
        service.refresh_now()
    second = await service.wait_for_update(first.sequence, timeout=1.0)
    assert second.sequence == first.sequence + 1
    assert second.tick is not None and first.tick is not None and second.tick > first.tick
    assert second.events == ()
    assert service.client.stats.max_in_flight <= 3
    await service.stop()


async def test_compatibility_scene_catalog_is_cached_per_slot_generation(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    service = TelemetryService(FastSimHttpClient(config, transport=fake_server.transport))
    await service.start()
    await service.set_view("scene")
    sequence = service.latest.sequence
    first = await service.wait_for_update(sequence, timeout=1.0)
    assert "objects.block" in repr(first.scene_catalog)
    while fake_server.counts[("GET", "/api/v1/scene/state")] < 3:
        first = await service.wait_for_update(first.sequence, timeout=1.0)
    assert fake_server.counts[("GET", "/api/v1/scene/catalog")] == 1
    assert fake_server.counts[("GET", "/api/v1/scene/state")] >= 3
    await service.stop()
