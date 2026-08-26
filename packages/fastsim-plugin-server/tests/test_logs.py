from __future__ import annotations

import asyncio
import json

import pytest

from fastsim_plugin_server.logs import ServerLogBuffer


@pytest.mark.asyncio
async def test_log_ring_is_bounded_cursor_addressable_and_redacted() -> None:
    logs = ServerLogBuffer(capacity=16)
    for index in range(20):
        await logs.publish(
            level="error" if index == 19 else "info",
            source="fastsim.application",
            event="launch.open.failed" if index == 19 else "launch.open.started",
            message=f"event {index} at /srv/private/scene.usd?token=secret-{index}",
            run_id="run-1",
            generation=1,
        )

    first = await logs.page(after_sequence=0, limit=5, wait_s=0.0)
    assert first["oldest_sequence"] == 5
    assert first["latest_sequence"] == 20
    assert first["dropped_before"] is True
    assert first["has_more"] is True
    assert len(first["entries"]) == 5
    serialized = json.dumps(first)
    assert "/srv/private" not in serialized
    assert "secret-" not in serialized

    tail = await logs.page(after_sequence=19, limit=10, wait_s=0.0)
    assert [entry["sequence"] for entry in tail["entries"]] == [20]
    assert tail["next_after_sequence"] == 20


@pytest.mark.asyncio
async def test_log_long_poll_wakes_on_next_event_and_close() -> None:
    logs = ServerLogBuffer(capacity=16)
    waiting = asyncio.create_task(logs.page(after_sequence=0, limit=10, wait_s=1.0))
    await asyncio.sleep(0)
    await logs.publish(
        level="info",
        source="server",
        event="server.ready",
        message="ready",
    )
    page = await asyncio.wait_for(waiting, timeout=0.2)
    assert [entry["event"] for entry in page["entries"]] == ["server.ready"]

    closed_wait = asyncio.create_task(logs.page(after_sequence=1, limit=10, wait_s=1.0))
    await asyncio.sleep(0)
    await logs.close()
    assert (await asyncio.wait_for(closed_wait, timeout=0.2))["entries"] == []
