from __future__ import annotations

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.blueprint import compile_blueprint
from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime
from fastsim_plugin_mission.evaluation.models import EvaluationError, EvaluationReadError, EvidenceStamp
from fastsim_plugin_mission.plugin import _BlueprintDriver
from fastsim_plugin_mission.simulation_wait import wait_simulation_duration
from tests.evaluation.test_scene import NotifyingScene, waiting_port


def document(**fields):
    return {'schema': 'mission-blueprint/3', 'name': 'coffee', 'entry': 'brew',
            'brew': {'kind': 'simulation_wait', 'duration_simulation_seconds': 30.,
                     'timeout_s': 600., **fields, 'next': {'success': ['done']}},
            'done': {'kind': 'success'}}


@pytest.mark.parametrize('value', [0, -1, True, float('inf'), float('nan'), '30'])
def test_wait_duration_rejected_at_compile(value):
    with pytest.raises(BlueprintCompileError):
        compile_blueprint(document(duration_simulation_seconds=value))


def test_wait_requires_explicit_wall_timeout_and_preserves_checkpoint_restriction():
    raw = document()
    del raw['brew']['timeout_s']
    with pytest.raises(BlueprintCompileError):
        compile_blueprint(raw)
    graph = compile_blueprint(document())
    assert graph.has_simulation_wait
    assert not graph.leaves
    assert not admit_blueprint(graph).units
    assert graph.linear_action_nodes() is None


def test_actual_blueprint_driver_counts_simulation_seconds():
    async def run():
        scene = NotifyingScene()
        port = waiting_port(scene)
        graph = compile_blueprint(document())
        plugin = SimpleNamespace(_simulation_wait_port=port)
        runtime = BlueprintRuntime(graph, _BlueprintDriver(plugin, admit_blueprint(graph)),
            ControlIdentity('run', 'mission', 'a'*64, graph.digest, 'execution'))
        task = asyncio.create_task(runtime.run())
        await asyncio.wait_for(scene.notices.started.wait(), 1.)
        assert not task.done()
        scene.notices.items.put_nowait(lambda: scene.advance(tick=3010))
        result = await asyncio.wait_for(task, 1.)
        assert result.status == 'succeeded'
        assert scene.notices.close_count == 1
    asyncio.run(run())


def test_paused_time_is_not_counted_and_cancel_closes_subscription():
    async def run():
        scene = NotifyingScene()
        task = asyncio.create_task(wait_simulation_duration(waiting_port(scene), 30., timeout_s=600.))
        await asyncio.wait_for(scene.notices.started.wait(), 1.)
        # A committed publication at unchanged simulation time cannot finish.
        observed = asyncio.Event()
        def paused():
            delta = scene.advance(tick=10)
            observed.set()
            return delta
        scene.notices.items.put_nowait(paused)
        await asyncio.wait_for(observed.wait(), 1.)
        assert not task.done()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert scene.notices.close_count == 1
    asyncio.run(run())


def test_reset_during_wait_fails_instead_of_completing():
    async def run():
        scene = NotifyingScene()
        task = asyncio.create_task(wait_simulation_duration(waiting_port(scene), 30., timeout_s=600.))
        await asyncio.wait_for(scene.notices.started.wait(), 1.)
        def reset():
            delta = scene.advance(tick=3010)
            return replace(delta, generation=2)
        scene.notices.items.put_nowait(reset)
        with pytest.raises(EvaluationReadError, match='reset/restore'):
            await asyncio.wait_for(task, 1.)
        assert scene.notices.close_count == 1
    asyncio.run(run())


def test_wall_timeout_does_not_claim_simulation_duration_and_closes_subscription():
    async def run():
        scene = NotifyingScene()
        with pytest.raises(TimeoutError):
            await wait_simulation_duration(waiting_port(scene), 30., timeout_s=.001)
        assert scene.notices.close_count == 1
        assert scene.dynamic.sim_time_s == .1
    asyncio.run(run())


@pytest.mark.parametrize('stale_at_start', [True, False])
def test_delayed_publication_is_replaced_before_it_can_count(stale_at_start):
    def stamp(tick):
        return EvidenceStamp('run', 1, tick, float(tick), tick, 1, 1, 'b'*64, 1, tick)

    async def run():
        stale = EvaluationReadError(EvaluationError('EVIDENCE_STALE', 'delayed'), stamp(10 if stale_at_start else 40))
        samples = iter([stale, stamp(11), stamp(41)] if stale_at_start else [stamp(10), stale, stamp(41)])
        waits = []
        async def snapshot():
            item = next(samples)
            if isinstance(item, Exception):
                raise item
            return SimpleNamespace(evidence=item)
        async def next_evidence(after, timeout_s):
            assert timeout_s > 0
            waits.append(after.sim_time_s)
        result = await wait_simulation_duration(SimpleNamespace(
            source=SimpleNamespace(snapshot=snapshot), next_evidence=next_evidence), 30., timeout_s=1.)
        assert result['start_sim_time_s'] == (11. if stale_at_start else 10.)
        assert result['end_sim_time_s'] == 41.
        assert waits == ([10., 11.] if stale_at_start else [10., 40.])
    asyncio.run(run())
