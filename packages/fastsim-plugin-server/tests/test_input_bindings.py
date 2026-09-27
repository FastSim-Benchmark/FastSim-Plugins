from __future__ import annotations

import asyncio
import hashlib
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
from pydantic import ValidationError

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.contract import LaunchMaterial
from fastsim_plugin_server.inputs import bind_launch_inputs
from fastsim_plugin_server.launch import LaunchSourceError
from fastsim_plugin_server.models import InputArtifact, RunLaunchRequest
from test_dynamic_launch import _Application, _client, _terminal, _upload_request

DATA = b'FSR direct storage fixture' * 1000
CONFIG = 'schema: fastsim/2\nplugins:\n  replay:\n    config:\n      source:\n        uri: input://trajectory\n'


@pytest.fixture
def storage():
    state = {'body': DATA, 'count': 0, 'length': None, 'status': 200, 'headers': []}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            state['count'] += 1
            state['headers'].append(self.headers.get('Authorization'))
            self.send_response(state['status'])
            if state['length'] is not None:
                self.send_header('Content-Length', str(state['length']))
            self.end_headers()
            self.wfile.write(state['body'])

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    state['url'] = f'http://127.0.0.1:{server.server_port}/object?signature=secret-url-token'
    try:
        yield state
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def artifact(storage, **changes):
    return {'url': storage['url'], 'headers': {'Authorization': 'Bearer secret-header-token'},
            'sha256': hashlib.sha256(DATA).hexdigest(), 'size': len(DATA), **changes}


def material(tmp_path, content=CONFIG, **kwargs):
    path = tmp_path / 'run.yaml'
    path.write_text(content)
    return LaunchMaterial(path, config_text=content, **kwargs)


def test_transient_values_excluded_from_public_dto(storage):
    body = _upload_request(content=CONFIG)
    body['input_artifacts'] = {'trajectory': artifact(storage)}
    payload = RunLaunchRequest.model_validate(body)
    assert payload.input_artifacts['trajectory'].url == storage['url']
    for value in (repr(payload), payload.model_dump_json()):
        assert 'secret-url-token' not in value
        assert 'secret-header-token' not in value
    assert payload.model_dump()['input_artifacts']['trajectory']['size'] == len(DATA)


@pytest.mark.parametrize('url', ['file:///tmp/private', 'ftp://a/b', 'http://a@b/c', 'https://a/b#c', 'http://a/b\r\nSecret: token', 'http://a:99999/x'])
def test_invalid_transfer_urls_rejected(url):
    with pytest.raises(ValidationError):
        InputArtifact(url=url, sha256='a' * 64, size=0)


def test_binding_limits_and_strict_fields(storage):
    for changes in ({'size': True}, {'size': 2 * 1024**3 + 1}, {'target_path': '/tmp/a'}, {'sha256': 'bad'}, {'headers': {'Host': 'evil'}}):
        with pytest.raises(ValidationError):
            InputArtifact.model_validate(artifact(storage, **changes))
    base = _upload_request(content=CONFIG)
    for bindings in ({str(n): artifact(storage) for n in range(17)},
                     {f'input{n}': artifact(storage, size=2 * 1024**3) for n in range(5)}):
        with pytest.raises(ValidationError):
            RunLaunchRequest.model_validate({**base, 'input_artifacts': bindings})


@pytest.mark.asyncio
async def test_source_preserved_cache_verified_and_concurrent(storage, tmp_path):
    original = material(tmp_path)
    bindings = {'trajectory': InputArtifact.model_validate(artifact(storage))}
    first, second = await asyncio.gather(bind_launch_inputs(original, bindings), bind_launch_inputs(original, bindings))
    assert first.config_text == second.config_text
    assert original.config_path.read_text() == CONFIG
    assert 'input://' not in first.config_text and 'secret-' not in first.config_text
    assert storage['count'] == 1
    assert storage['headers'] == ['Bearer secret-header-token']
    cached = tmp_path / '.fastsim-inputs' / bindings['trajectory'].sha256
    assert cached.read_bytes() == DATA
    assert cached.stat().st_mode & 0o777 == 0o600
    cached.write_bytes(b'corrupted')
    await bind_launch_inputs(original, bindings)
    assert storage['count'] == 2 and cached.read_bytes() == DATA
    assert not list(cached.parent.glob('.pending-*'))


@pytest.mark.asyncio
@pytest.mark.parametrize('kind', ['truncated', 'oversized', 'digest', 'length', 'status'])
async def test_integrity_failure_never_publishes(storage, tmp_path, kind):
    if kind == 'truncated': storage['body'] = DATA[:-1]
    if kind == 'oversized': storage['body'] = DATA + b'x'
    if kind == 'digest': storage['body'] = b'x' * len(DATA)
    if kind == 'length': storage['length'] = len(DATA) + 1
    if kind == 'status': storage['status'] = 403
    with pytest.raises(LaunchSourceError) as error:
        await bind_launch_inputs(material(tmp_path), {'trajectory': InputArtifact.model_validate(artifact(storage))})
    assert 'secret-' not in str(error.value)
    assert not list((tmp_path / '.fastsim-inputs').glob('.pending-*'))
    assert not (tmp_path / '.fastsim-inputs' / hashlib.sha256(DATA).hexdigest()).exists()
    assert (tmp_path / 'run.yaml').read_text() == CONFIG


@pytest.mark.asyncio
@pytest.mark.parametrize('content,bindings', [(CONFIG, {}), ('schema: fastsim/2\n', True), (CONFIG.replace('input://trajectory', 'input://trajectory/bad'), True), (CONFIG + '        sha256: wrong\n', True)])
async def test_unresolved_unused_and_conflicting_rejected_before_transfer(storage, tmp_path, content, bindings):
    values = {'trajectory': InputArtifact.model_validate(artifact(storage))} if bindings else {}
    with pytest.raises(LaunchSourceError):
        await bind_launch_inputs(material(tmp_path, content), values)
    assert storage['count'] == 0


@pytest.mark.asyncio
async def test_bound_asset_config_preserves_original_and_project(storage, tmp_path):
    source = material(tmp_path)
    bound = tmp_path / 'bound.yaml'
    bound.write_text(CONFIG)
    selected = LaunchMaterial(bound, bound_config_path=bound, asset_project_path=tmp_path / 'project.yaml', source_dir_fd=42)
    result = await bind_launch_inputs(selected, {'trajectory': InputArtifact.model_validate(artifact(storage))})
    assert 'input://' not in bound.read_text()
    assert source.config_path.read_text() == CONFIG
    assert result.asset_project_path == selected.asset_project_path and result.source_dir_fd == 42


@pytest.mark.asyncio
async def test_public_launch_capability_retry_secrets_and_compile_boundary(storage, tmp_path):
    materials = []
    def factory(value):
        materials.append(value)
        assert value.config_path.read_text() == value.config_text
        assert 'input://' not in value.config_text and 'secret-' not in value.config_text
        return _Application()
    api = create_http_app(None, application_factory=factory, settings=ServerSettings(upload_workspace=tmp_path))
    body = _upload_request(target_state='open', content=CONFIG)
    body['input_artifacts'] = {'trajectory': artifact(storage)}
    async with api.router.lifespan_context(api), await _client(api) as client:
        caps = (await client.get('/api/v1/capabilities')).json()['launch_input_artifacts']
        assert caps['schema'] == 'fastsim-launch-input-artifacts/1' and caps['max_items'] == 16
        response = await client.post('/api/v1/run/launch', json=body, headers={'Idempotency-Key': 'input-one'})
        assert response.status_code == 202, response.text
        terminal = await _terminal(client, response.json()['operation_id'])
        assert terminal['state'] == 'succeeded', terminal
        assert 'secret-' not in json.dumps(terminal)
        original = materials[0].staging_dir / 'run.yaml'
        assert original.read_text() == CONFIG
        retry = await client.post('/api/v1/run/launch', json=body, headers={'Idempotency-Key': 'input-one'})
        assert retry.json()['operation_id'] == response.json()['operation_id']
        body['input_artifacts']['trajectory']['url'] += '&changed=1'
        changed = await client.post('/api/v1/run/launch', json=body, headers={'Idempotency-Key': 'input-one'})
        assert changed.status_code == 409
        assert len(materials) == 1 and storage['count'] == 1


@pytest.mark.asyncio
async def test_public_launch_integrity_failure_prevents_compile(storage):
    storage['body'] = b'corrupt'
    api = create_http_app(None, application_factory=lambda value: pytest.fail('must not compile'))
    body = _upload_request(content=CONFIG)
    body['input_artifacts'] = {'trajectory': artifact(storage)}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post('/api/v1/run/launch', json=body, headers={'Idempotency-Key': 'input-failure'})
        assert response.status_code == 202
        terminal = await _terminal(client, response.json()['operation_id'])
        assert terminal['state'] == 'failed'
        assert 'secret-' not in json.dumps(terminal)


@pytest.mark.asyncio
async def test_cancellation_joins_worker_before_return(monkeypatch, tmp_path):
    from fastsim_plugin_server import inputs
    started, ended = threading.Event(), threading.Event()
    def blocked(material, bindings, cancel):
        started.set()
        assert cancel.wait(3)
        ended.set()
        raise LaunchSourceError('input_cancelled', 'cancelled')
    monkeypatch.setattr(inputs, '_bind', blocked)
    task = asyncio.create_task(bind_launch_inputs(material(tmp_path), {}))
    await asyncio.to_thread(started.wait, 3)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert ended.is_set()
