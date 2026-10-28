"""Small CPU contracts for repository-authoritative portable model staging."""
import copy
import hashlib
import io
import json
from pathlib import Path
import struct

import pytest
import yaml

from fastsim_plugin_mission.evaluation import model_prepare
from fastsim_plugin_mission.evaluation.model_prepare import prepare_model, tensor_contract


def _hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _record(root, path):
    return dict(repository_path=str(path.relative_to(root)), sha256=_hash(path), size=path.stat().st_size)


@pytest.fixture
def model(tmp_path):
    root = tmp_path / 'rpl'
    root.mkdir()
    validator = root / 'src/robot_policy_lab/infer_config.py'
    validator.parent.mkdir(parents=True)
    validator.write_text("def validate(entry):\n assert entry['schema'] == 'rpl-infer/1'\n assert entry['cases']\n")
    source = root / 'metadata'
    source.mkdir()
    train = source / 'train_config.json'
    train.write_text(json.dumps(dict(policy=dict(type='pi05', pretrained_path='/publisher/training/old'))))
    inference = source / 'inference.yaml'
    behavior = dict(action_profile='arbitrary-profile', chunk_steps=8, joint_interpolation=True,
                    hold_left=True, arm_reference='measured', source_hz=30, physics_hz=60)
    inference.write_text(yaml.safe_dump(dict(behavior, scene='/publisher/scene.yaml', dataset='/publisher/data')))
    entry_path = root / 'entry.yaml'
    entry = dict(schema='rpl-infer/1', name='generic-test', policy=dict(model='pi05',checkpoint='old'),
                 execution=dict(execution_preset='publisher-preset'), defaults=dict(gt_state='metadata-only.npy'),
                 cases=[dict(name='seed42', label='Seed42', sample='generic', frames=50, seed=42)], runtime='local')
    entry_path.write_text(yaml.safe_dump(entry))
    cache = tmp_path / 'worker-cache'
    cache.mkdir()
    header = {'layer.weight':dict(dtype='F32',shape=[1],data_offsets=[0,4]),
              'normalize_inputs.buffer_state.min':dict(dtype='F32',shape=[1],data_offsets=[4,8])}
    payload = json.dumps(header).encode()
    weights = cache / 'model.safetensors'
    weights.write_bytes(struct.pack('<Q',len(payload))+payload+struct.pack('<ff',1,2))
    sidecar = dict(schema='rpl-serving-inputs/1', entry=_record(root,entry_path),
                   inference=_record(root,inference),instruction='Publisher instruction.',
                   provenance=dict(authority='publisher original sources'),
                   files=[dict(path='model.safetensors',sha256=_hash(weights),size=weights.stat().st_size,source='checkpoint'),
                          dict(path='train_config.json',**_record(root,train))], model_contract=tensor_contract(weights))
    manifest = root / 'serving-inputs.json'

    def publish():
        manifest.write_text(json.dumps(sidecar))

    def run(**kwargs):
        return prepare_model(repository_root=root, model_inputs=manifest.relative_to(root),
                             checkpoint_uri='s3://operator/models/selected',checkpoint_cache=cache,
                             output_directory=tmp_path/'output',offline=True,**kwargs)
    publish()
    return dict(root=root,cache=cache,sidecar=sidecar,manifest=manifest,publish=publish,run=run,
                inference=inference,train=train,entry=entry,entry_path=entry_path,behavior=behavior,tmp=tmp_path)


def test_staging_preserves_publisher_semantics_and_original_bytes(model):
    before = model['inference'].read_bytes(),model['train'].read_bytes()
    result = model['run']()
    generated = yaml.safe_load(Path(result['entry']['local']).read_text())
    projected = yaml.safe_load((model['tmp']/'output/inference.yaml').read_text())
    assert projected == model['behavior']
    assert generated['execution'] == model['entry']['execution']
    assert generated['policy']['checkpoint'] == 's3://operator/models/selected'
    assert generated['cases'] == [dict(model['entry']['cases'][0],inference_config=str(model['tmp']/'output/inference.yaml'),
                                     inference_config_sha256=_hash(model['tmp']/'output/inference.yaml'))]
    assert result['inference_projection']['omitted_metadata_fields'] == ['dataset','scene']
    assert (model['inference'].read_bytes(),model['train'].read_bytes()) == before
    assert (model['cache']/'train_config.json').read_bytes() == before[1]
    receipt = json.loads(Path(result['model_artifacts']['local']).read_text())
    assert receipt['authority'] == 'deployment_content_receipt'
    assert receipt['checkpoint_uri'] == generated['policy']['checkpoint']
    assert '/publisher/' not in yaml.safe_dump(generated)
    assert result['scoring_or_simulation_assets_modified'] is False


def test_cached_staging_is_repeatable(model):
    first = model['run']()
    second = model['run']()
    assert first['entry'] == second['entry']
    assert all(row['cache_hit'] for row in second['files'])


def test_wrong_weight_is_rejected_without_repairing_or_overwriting(model):
    weights=model['cache']/'model.safetensors'
    original=weights.read_bytes()
    weights.write_bytes(original[:-1]+bytes([original[-1]^1]))
    with pytest.raises(ValueError,match='SHA256 mismatch'):
        model['run']()
    assert weights.read_bytes() != original


def test_tampered_repository_inference_is_rejected(model):
    model['inference'].write_text('hold_left: false\n')
    with pytest.raises(ValueError,match='SHA256 mismatch'):
        model['run']()


def test_tensor_or_normalization_fingerprint_must_match(model):
    model['sidecar']['model_contract']['normalization_buffers'][0]['sha256']='0'*64
    model['publish']()
    with pytest.raises(ValueError,match='tensor/normalization contract'):
        model['run']()


@pytest.mark.parametrize('name',['../outside','/absolute','a/../b','a\\b'])
def test_repository_path_escape_is_rejected(model,name):
    model['sidecar']['inference']['repository_path']=name
    model['publish']()
    with pytest.raises(ValueError,match='Unsafe serving input path'):
        model['run']()


def test_multi_case_requires_explicit_selection_and_keeps_selected_seed(model):
    model['entry']['cases'].append(dict(model['entry']['cases'][0],name='seed43',seed=43))
    model['entry_path'].write_text(yaml.safe_dump(model['entry']))
    model['sidecar']['entry']=_record(model['root'],model['entry_path'])
    model['publish']()
    with pytest.raises(ValueError,match='explicit --case'):
        model['run']()
    receipt=model['run'](case_name='seed43')
    generated=yaml.safe_load(Path(receipt['entry']['local']).read_text())
    assert len(generated['cases'])==1 and generated['cases'][0]['seed']==43


def test_missing_offline_weight_never_attempts_network(model,monkeypatch):
    (model['cache']/'model.safetensors').unlink()
    monkeypatch.setattr(model_prepare,'make_client',lambda _:pytest.fail('network'))
    with pytest.raises(ValueError,match='Offline checkpoint file'):
        model['run']()


def test_symlink_outside_worker_cache_is_rejected(model):
    target=model['cache']/'model.safetensors'
    outside=model['tmp']/'other-model.safetensors'
    target.rename(outside)
    target.symlink_to(outside)
    with pytest.raises(ValueError,match='symlink escapes'):
        model['run']()


def test_duplicate_or_incomplete_contract_is_rejected(model):
    model['sidecar']['files'].append(copy.deepcopy(model['sidecar']['files'][0]))
    model['publish']()
    with pytest.raises(ValueError,match='duplicate or incomplete'):
        model['run']()


def test_prepared_output_cannot_modify_checkpoint_cache(model):
    with pytest.raises(ValueError,match='separate directories'):
        prepare_model(repository_root=model['root'],model_inputs=model['manifest'].relative_to(model['root']),
                      checkpoint_uri='s3://operator/models/selected',checkpoint_cache=model['cache'],
                      output_directory=model['cache'],offline=True)


def test_checkpoint_file_cannot_have_unpinned_size_or_digest(model):
    model['sidecar']['files'][0].pop('size')
    model['publish']()
    with pytest.raises(ValueError,match='explicit nonnegative integer'):
        model['run']()


def test_operator_checkpoint_uri_is_downloaded_and_verified(model, monkeypatch):
    weights = model['cache']/'model.safetensors'
    payload = weights.read_bytes()
    weights.unlink()
    requests = []

    class Client:
        def get_object(self, **kwargs):
            requests.append(kwargs)
            return dict(Body=io.BytesIO(payload), ContentLength=len(payload), ETag='test-object')

    monkeypatch.setattr(model_prepare, 'make_client', lambda settings: Client())
    audit = prepare_model(repository_root=model['root'], model_inputs=model['manifest'].relative_to(model['root']),
                          checkpoint_uri='s3://operator/replicated-model', checkpoint_cache=model['cache'],
                          output_directory=model['tmp']/'download-output', offline=False)
    assert requests == [dict(Bucket='operator', Key='replicated-model/model.safetensors')]
    assert audit['files'][0]['cache_hit'] is False
    assert weights.read_bytes() == payload


def test_corrupt_download_never_publishes_checkpoint_file(model, monkeypatch):
    weights = model['cache']/'model.safetensors'
    weights.unlink()

    class Client:
        def get_object(self, **kwargs):
            return dict(Body=io.BytesIO(b'wrong object'), ContentLength=12)

    monkeypatch.setattr(model_prepare, 'make_client', lambda settings: Client())
    with pytest.raises(ValueError, match='size mismatch'):
        prepare_model(repository_root=model['root'], model_inputs=model['manifest'].relative_to(model['root']),
                      checkpoint_uri='s3://operator/wrong-model', checkpoint_cache=model['cache'],
                      output_directory=model['tmp']/'download-output', offline=False)
    assert not weights.exists()
