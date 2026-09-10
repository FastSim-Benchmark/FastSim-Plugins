"""Settling retries consume simulator progress, never repeated cached captures."""
import asyncio
from types import SimpleNamespace

import pytest
from fastsim.control import ControlObservationRef

from fastsim_plugin_mission.plugin import MissionPlugin, PluginContractError


def test_settle_wait_requires_elapsed_simulation_time_and_closes_subscription():
    async def scenario():
        after = ControlObservationRef('run', 1, 7, .07, 7, 7, 'fastsim.observation/1')
        states = iter((
            SimpleNamespace(run_id='run', generation=1, sim_tick=7, sim_time_s=.07),
            SimpleNamespace(run_id='run', generation=1, sim_tick=7, sim_time_s=.07),
            SimpleNamespace(run_id='run', generation=1, sim_tick=8, sim_time_s=.08),
            SimpleNamespace(run_id='run', generation=1, sim_tick=12, sim_time_s=.12),
            SimpleNamespace(run_id='run', generation=1, sim_tick=13, sim_time_s=.13),
        ))
        waits = []
        closed = []
        async def get_async(*, timeout):
            assert timeout > 0
            waits.append(True)
        subscription = SimpleNamespace(get_async=get_async, close=lambda: closed.append(True))
        plugin = SimpleNamespace(_motion_timeout_s=1., _blueprint_scene_query=SimpleNamespace(
            subscribe=lambda **_: subscription, state=lambda: next(states)))
        await MissionPlugin._wait_for_carrier_settle(plugin, after)
        assert 3 <= len(waits) <= 4
        assert closed == [True]
    asyncio.run(scenario())


@pytest.mark.parametrize('failure', ['generation', 'run', 'timeout', 'cancel'])
def test_settle_wait_rejects_reset_and_unavailable_progress_and_always_closes(failure):
    async def scenario():
        after = ControlObservationRef('run', 1, 7, .07, 7, 7, 'fastsim.observation/1')
        state = SimpleNamespace(run_id='other' if failure == 'run' else 'run',
                                generation=2 if failure == 'generation' else 1,
                                sim_tick=7, sim_time_s=.07)
        closed = []
        async def get_async(*, timeout):
            if failure == 'cancel':
                raise asyncio.CancelledError
            raise TimeoutError('fixture has no new physics tick')
        subscription = SimpleNamespace(get_async=get_async, close=lambda: closed.append(True))
        plugin = SimpleNamespace(_motion_timeout_s=1., _blueprint_scene_query=SimpleNamespace(
            subscribe=lambda **_: subscription, state=lambda: state))
        error = asyncio.CancelledError if failure == 'cancel' else PluginContractError
        with pytest.raises(error):
            await MissionPlugin._wait_for_carrier_settle(plugin, after)
        assert closed == [True]
    asyncio.run(scenario())
