"""Public Run state follows autonomous completion without restarting the simulator."""
from types import SimpleNamespace
import pytest
from fastsim.api import ApplicationSnapshot, ApplicationState
from fastsim.runtime import RuntimeSnapshot, RuntimeState
from fastsim_plugin_server import create_http_app
from fastsim_plugin_server.application import _realtime_run_document
from test_server import FakeApplication, _client, _start_run, _poll_terminal

@pytest.mark.asyncio
@pytest.mark.parametrize('reader', ['run', 'snapshot', 'realtime'])
async def test_autonomous_stop_updates_all_run_views_once_and_preserves_close(reader):
    fake = FakeApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        assert fake.snapshot_calls == 0
        fake.snapshot_value = ApplicationSnapshot(run_id='demo', plan_digest='a'*64, state=ApplicationState.STOPPED, runtime=RuntimeSnapshot(run_id='demo', state=RuntimeState.PAUSED, tick=366, sim_time_seconds=6.1, wall_time_seconds=3., generation=1), plugins=None, failures=(), application_thread_id=123)
        controller = api.state.fastsim_controller
        if reader == 'realtime':
            view = await _realtime_run_document(controller)
            assert view['lifecycle_state'] == 'stopped'
        else:
            response = await client.get('/api/v1/run' + ('/snapshot' if reader == 'snapshot' else ''))
            assert response.status_code == 200
        run = (await client.get('/api/v1/run')).json()
        assert run['lifecycle_state'] == 'stopped'
        assert run['ready'] is False and run['accepting_work'] is False
        assert run['allowed_lifecycle_actions'] == ['close']
        assert fake.snapshot_calls == 1
        entries = (await client.get('/api/v1/logs', params={'limit':500})).json()['entries']
        stopped = [e for e in entries if e['event'] == 'application.stopped']
        assert len(stopped) == 1 and stopped[0]['level'] == 'info'
        assert not [e for e in entries if e['event'] in ('application.failed', 'runtime.failed')]
        operation = await client.post('/api/v1/run/close')
        assert operation.status_code == 202
        assert (await _poll_terminal(client, operation.json()['operation_id']))['state'] == 'succeeded'

@pytest.mark.asyncio
async def test_autonomous_stop_cannot_overwrite_new_generation_or_application():
    fake = FakeApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        controller = api.state.fastsim_controller
        snapshot = SimpleNamespace(state='stopped')
        await controller.reconcile_application_snapshot(snapshot, application=FakeApplication(), generation=controller._slot_generation)
        await controller.reconcile_application_snapshot(snapshot, application=fake, generation=controller._slot_generation-1)
        assert controller.lifecycle_state == 'running'
        assert controller.ready is True
