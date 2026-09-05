from __future__ import annotations

import asyncio

import pytest
from tests.evaluation.test_scene import NotifyingScene, waiting_port

from fastsim_plugin_mission.evaluation import EvaluationReadError


def test_ready_acknowledges_subscription_before_any_followup_read_and_cancel_closes_it():
    async def run():
        scene = NotifyingScene()
        port = waiting_port(scene)
        initial = await port.evaluate("placement")
        initial_reads = scene.reads
        ready = asyncio.Event()
        calls = []

        def acknowledge():
            assert scene.subscribe_count == 1
            assert not scene.notices.closed
            assert scene.reads == initial_reads
            calls.append("armed")
            ready.set()

        task = asyncio.create_task(port.next_evidence(initial.evidence, 1, on_ready=acknowledge))
        await asyncio.wait_for(ready.wait(), 1)
        await asyncio.wait_for(scene.notices.started.wait(), 1)
        assert calls == ["armed"]
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert scene.notices.close_count == 1
    asyncio.run(run())


@pytest.mark.parametrize("fault", ["closed", "dropped"])
def test_broken_subscription_never_announces_ready(fault):
    async def run():
        scene = NotifyingScene()
        port = waiting_port(scene)
        initial = await port.evaluate("placement")
        setattr(scene.notices, fault, True if fault == "closed" else 1)
        calls = []
        with pytest.raises(EvaluationReadError):
            await port.next_evidence(initial.evidence, 1, on_ready=lambda: calls.append("armed"))
        assert calls == []
        assert scene.notices.close_count == 1
    asyncio.run(run())


def test_callback_failure_still_closes_owned_subscription():
    async def run():
        scene = NotifyingScene()
        port = waiting_port(scene)
        initial = await port.evaluate("placement")

        def rejected():
            raise ValueError("consumer no longer active")

        with pytest.raises(ValueError, match="consumer no longer active"):
            await port.next_evidence(initial.evidence, 1, on_ready=rejected)
        assert scene.notices.close_count == 1
    asyncio.run(run())
