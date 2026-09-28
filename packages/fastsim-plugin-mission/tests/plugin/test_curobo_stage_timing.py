from __future__ import annotations

import asyncio
import logging
from threading import Event

import pytest
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from tests.plugin.test_fastsim_contract import _binding


@pytest.mark.parametrize("label", ["curobo-plan:00000013:0000", "unrelated-work"])
@pytest.mark.parametrize("fail", [False, True])
def test_thread_timing_preserves_return_error_and_cleanup(caplog, label, fail):
    caplog.set_level(logging.INFO, logger=mission_module.__name__)
    plugin = plugin_factory().create(_binding())
    sentinel = object()
    failure = ValueError("diagnostic failure")

    def work():
        if fail:
            raise failure
        return sentinel

    async def scenario():
        if fail:
            with pytest.raises(ValueError) as caught:
                await plugin._run_retained_thread(label, work)
            assert caught.value is failure
        else:
            assert await plugin._run_retained_thread(label, work) is sentinel
        assert not plugin._retained_thread_tasks

    asyncio.run(scenario())
    messages = [r.getMessage() for r in caplog.records if "cuRobo stage label=" in r.getMessage()]
    assert len(messages) == int(label.startswith("curobo-"))
    if messages:
        assert f"label={label}" in messages[0]
        assert float(messages[0].split("elapsed_s=")[1]) >= 0


def test_cancelled_timed_thread_is_drained_before_logging(caplog):
    caplog.set_level(logging.INFO, logger=mission_module.__name__)
    plugin = plugin_factory().create(_binding())

    async def scenario():
        loop = asyncio.get_running_loop()
        entered = asyncio.Event()
        cancelled = asyncio.Event()
        release = Event()
        finished = Event()

        def work():
            loop.call_soon_threadsafe(entered.set)
            assert release.wait(5.0), "test did not release the worker"
            finished.set()

        pending = asyncio.create_task(plugin._run_retained_thread(
            "curobo-plan:00000013:0000", work, on_cancel=cancelled.set,
        ))
        try:
            await asyncio.wait_for(entered.wait(), timeout=2.0)
            pending.cancel()
            await asyncio.wait_for(cancelled.wait(), timeout=2.0)
            assert not finished.is_set() and not pending.done()
            assert not any("cuRobo stage label=" in r.getMessage() for r in caplog.records)
            release.set()
            with pytest.raises(asyncio.CancelledError):
                await asyncio.wait_for(pending, timeout=2.0)
            assert finished.is_set() and not plugin._retained_thread_tasks
        finally:
            release.set()
            if not pending.done():
                with pytest.raises(asyncio.CancelledError):
                    await asyncio.wait_for(pending, timeout=2.0)

    asyncio.run(scenario())
    assert sum("cuRobo stage label=" in r.getMessage() for r in caplog.records) == 1
