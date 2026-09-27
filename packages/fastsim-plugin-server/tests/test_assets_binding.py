from pathlib import Path
from types import SimpleNamespace

import pytest
from pydantic import ValidationError
from fastsim_plugin_server.assets import bind_launch_assets
from fastsim_plugin_server.contract import LaunchMaterial
from fastsim_plugin_server.launch import LaunchSourceError, LaunchSourceStore
from fastsim_plugin_server.models import RunLaunchRequest


def test_data_binding_is_optional_and_strict():
    base = {'schema': 'fastsim-run-launch/1', 'source': {'kind': 'upload', 'filename': 'run.yaml', 'content': 'schema: fastsim/2'}}
    assert RunLaunchRequest.model_validate(base).data_binding is None
    base['data_binding'] = {'service_url': 'https://assets.test', 'asset_library': 'demo', 'token': 'forbidden'}
    with pytest.raises(ValidationError):
        RunLaunchRequest.model_validate(base)


def test_server_enforces_optional_operator_allowlist(monkeypatch, tmp_path):
    monkeypatch.setenv('FASTSIM_DATA_SERVICES', 'https://allowed.test')
    binding = SimpleNamespace(service_url='https://untrusted.test', asset_library='demo', result_library=None)
    with pytest.raises(LaunchSourceError, match='not configured'):
        bind_launch_assets(LaunchMaterial(tmp_path / 'run.yaml'), binding)


def test_server_binds_config_without_changing_source_ownership(monkeypatch, tmp_path):
    import fastsim_assets_client
    run = tmp_path / 'bound.yaml'
    project = tmp_path / 'assets_lib' / 'project.yaml'
    monkeypatch.setenv('FASTSIM_DATA_SERVICES', 'https://assets.test')
    def bind(path, **kwargs):
        assert kwargs['config_text'] == 'source: captured'
        assert kwargs['token'] == 'scoped-job-token'
        return run, project, {'downloaded_bytes': 0}
    monkeypatch.setattr(fastsim_assets_client, 'bind_assets', bind)
    material = LaunchMaterial(tmp_path / 'original.yaml', config_text='source: captured', source_dir_fd=12)
    class Client:
        def __init__(self, service_url, *, token):
            assert token == 'scoped-job-token'
        def request(self, method, path):
            assert path == 'jobs/job1'
            return {'job_id': 'job1', 'authenticated_job_id': 'job1', 'asset_library': 'demo', 'result_library': 'results', 'write_prefix': 'results/job1/'}
        def close(self):
            pass
    monkeypatch.setattr(fastsim_assets_client, 'AssetsClient', Client)
    binding = SimpleNamespace(service_url='https://assets.test', asset_library='demo', result_library='results', job_id='job1', job_token='scoped-job-token')
    result = bind_launch_assets(material, binding)
    assert result.config_path == run and result.asset_project_path == project
    assert result.source_dir_fd == 12 and result.config_text is None
    assert result.result_library == 'results'


def test_browser_binding_never_falls_back_to_operator_token(monkeypatch, tmp_path):
    monkeypatch.setenv('FASTSIM_DATA_SERVICES', 'https://assets.test')
    monkeypatch.setenv('FASTSIM_DATA_TOKEN', 'operator-secret')
    binding = SimpleNamespace(service_url='https://assets.test', asset_library='demo', result_library='results')
    with pytest.raises(LaunchSourceError, match='scoped'):
        bind_launch_assets(LaunchMaterial(tmp_path / 'run.yaml'), binding)


def test_job_token_not_in_dto_dump_or_repr():
    value = {'schema': 'fastsim-run-launch/1', 'source': {'kind': 'upload', 'filename': 'run.yaml', 'content': 'schema: fastsim/2'},
             'data_binding': {'service_url': 'https://assets.test', 'asset_library': 'demo', 'job_id': 'job1', 'job_token': 'scoped-secret-token'}}
    request = RunLaunchRequest.model_validate(value)
    assert request.data_binding.job_token == 'scoped-secret-token'
    assert 'scoped-secret-token' not in request.model_dump_json()
    assert 'scoped-secret-token' not in repr(request)


def test_mismatched_job_scope_rejected_before_download(monkeypatch, tmp_path):
    import fastsim_assets_client
    monkeypatch.setenv('FASTSIM_DATA_SERVICES', 'https://assets.test')
    class Client:
        def __init__(self, *args, **kwargs):
            pass
        def request(self, *args):
            return {'job_id': 'job1', 'asset_library': 'other-users-library', 'result_library': 'results', 'write_prefix': 'results/job1/'}
        def close(self):
            pass
    monkeypatch.setattr(fastsim_assets_client, 'AssetsClient', Client)
    monkeypatch.setattr(fastsim_assets_client, 'bind_assets', lambda *a, **k: pytest.fail('must not download'))
    binding = SimpleNamespace(service_url='https://assets.test', asset_library='demo', result_library='results', job_id='job1', job_token='scoped-job-token')
    with pytest.raises(LaunchSourceError, match='does not authorize'):
        bind_launch_assets(LaunchMaterial(tmp_path / 'run.yaml'), binding)


def test_owner_grant_cannot_substitute_for_scoped_job_token(monkeypatch, tmp_path):
    import fastsim_assets_client
    monkeypatch.setenv('FASTSIM_DATA_SERVICES', 'https://assets.test')
    class Client:
        def __init__(self, *args, **kwargs):
            pass
        def request(self, *args):
            return {'job_id': 'job1', 'authenticated_job_id': None, 'asset_library': 'demo', 'result_library': 'results', 'write_prefix': 'results/job1/'}
        def close(self):
            pass
    monkeypatch.setattr(fastsim_assets_client, 'AssetsClient', Client)
    monkeypatch.setattr(fastsim_assets_client, 'bind_assets', lambda *a, **k: pytest.fail('must not download'))
    binding = SimpleNamespace(service_url='https://assets.test', asset_library='demo', result_library='results', job_id='job1', job_token='broad-owner-grant')
    with pytest.raises(LaunchSourceError, match='does not authorize'):
        bind_launch_assets(LaunchMaterial(tmp_path / 'run.yaml'), binding)


def test_default_unrestricted_destination_still_requires_scoped_job(monkeypatch, tmp_path):
    monkeypatch.delenv('FASTSIM_DATA_SERVICES', raising=False)
    binding = SimpleNamespace(service_url='http://192.168.0.99:8003', asset_library='demo', result_library='results')
    with pytest.raises(LaunchSourceError, match='scoped'):
        bind_launch_assets(LaunchMaterial(tmp_path/'run.yaml'), binding)


@pytest.mark.parametrize('prefix', ['/escape', '../escape', 'a/../b', 'a//b', 'a/.private', 's3://bucket', 'a\\b', '%2e%2e'])
def test_launch_prefix_rejects_unsafe_paths(prefix):
    payload = {'schema':'fastsim-run-launch/1', 'source':{'kind':'upload','filename':'run.yaml','content':'schema: fastsim/2'}, 'results_prefix':prefix}
    with pytest.raises(ValidationError):
        RunLaunchRequest.model_validate(payload)


def test_scoped_batch_binding_preserves_prefix_and_rejects_other_batch(monkeypatch, tmp_path):
    import fastsim_assets_client
    monkeypatch.delenv('FASTSIM_DATA_SERVICES', raising=False)
    class Client:
        def __init__(self,*args,**kwargs): pass
        def close(self): pass
        def request(self,*args):
            return {'job_id':'job1','authenticated_job_id':'job1','asset_library':'demo','result_library':'results','write_prefix':'results/coffee/batch1/job1/'}
    monkeypatch.setattr(fastsim_assets_client,'AssetsClient',Client)
    monkeypatch.setattr(fastsim_assets_client,'bind_assets',lambda *args,**kwargs:(tmp_path/'bound.yaml',tmp_path/'project.yaml',{}))
    binding = SimpleNamespace(service_url='http://192.168.0.99:8003',asset_library='demo',result_library='results',results_prefix='coffee/batch1',job_id='job1',job_token='scoped-job-token')
    result = bind_launch_assets(LaunchMaterial(tmp_path/'run.yaml'),binding)
    assert result.results_prefix == 'coffee/batch1'
    binding.results_prefix = 'coffee/batch2'
    with pytest.raises(LaunchSourceError,match='does not authorize'):
        bind_launch_assets(LaunchMaterial(tmp_path/'run.yaml'),binding)
