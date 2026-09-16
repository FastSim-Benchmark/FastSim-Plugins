from __future__ import annotations

import asyncio
from threading import Event, get_ident

import pytest
from fastsim.plan import freeze
from fastsim_plugin_mission_test_support.graphs import serial_task
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.task.result import Ok
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from tests.plugin.test_fastsim_contract import _action, _binding


@pytest.mark.parametrize("cancel", [False, True])
def test_solver_preparation_runs_off_loop_and_drains_before_cancel_cleanup(monkeypatch, cancel):
    async def scenario():
        loop = asyncio.get_running_loop()
        loop_thread = get_ident()
        entered = asyncio.Event()
        release = Event()
        finished = Event()
        closed = Event()
        prepare_threads = []

        class Session:
            def prepare(self):
                prepare_threads.append(get_ident())
                loop.call_soon_threadsafe(entered.set)
                assert release.wait(5.0), "test did not release preparation"
                finished.set()
                return SolverOk(None)

            def close(self):
                assert finished.is_set()
                closed.set()
                return SolverOk(None)

        session = Session()

        class Sessions:
            @staticmethod
            def create(specs, *, backend_registry, fixed_models):
                assert get_ident() != loop_thread
                return SolverOk(session)

        monkeypatch.setattr(mission_module, "UniSolverSession", Sessions)
        action = _action()
        action["motions"]["close"]["solver_profile"] = "arm"
        admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")
        assert isinstance(admitted, Ok)
        plugin = plugin_factory().create(_binding(config={"solvers": {"arm": {
            "backend": "curobo", "role": "arm", "config": {
                "robot_config": {"robot_cfg": {}}, "world_filter_radius": 3.0,
                "publish_model_descriptor": True,
            },
        }}}))
        pending = asyncio.create_task(plugin._prepare_solver_session_async(admitted.value))
        try:
            await asyncio.wait_for(entered.wait(), timeout=2.0)
            assert len(prepare_threads) == 1
            assert prepare_threads[0] != loop_thread
            assert not pending.done()
            if cancel:
                pending.cancel()
                turn = loop.create_future()
                loop.call_soon(turn.set_result, None)
                await turn
                assert not pending.done() and not closed.is_set()
            release.set()
            if cancel:
                with pytest.raises(asyncio.CancelledError):
                    await asyncio.wait_for(pending, timeout=2.0)
                assert closed.is_set()
            else:
                assert await asyncio.wait_for(pending, timeout=2.0) is session
                assert not closed.is_set()
                session.close()
            assert plugin._retained_thread_tasks == set()
        finally:
            release.set()
            if not pending.done():
                await asyncio.wait_for(pending, timeout=2.0)

    asyncio.run(scenario())
