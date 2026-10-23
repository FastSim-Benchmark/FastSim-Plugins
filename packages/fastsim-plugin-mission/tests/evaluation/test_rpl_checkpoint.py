import hashlib
import json

import pytest

from fastsim_plugin_mission.evaluation.rpl_checkpoint import prepare_serving_checkpoint


def checkpoint(tmp_path, dispatch=True):
    root = tmp_path/'original'
    root.mkdir()
    dataset = dict(repo_id='model-specific-normalization', root='/training/path', robot_type='g2')
    if dispatch:
        dataset['dataset_class'] = 'training.module:CachedDataset'
    train = dict(policy=dict(chunk_size=50, normalization_mapping=dict(ACTION='MIN_MAX')),
                 dataset_mixture=dict(datasets=[dataset]))
    (root/'train_config.json').write_text(json.dumps(train))
    (root/'model.safetensors').write_bytes(b'immutable-weights')
    (root/'inference.yaml').write_text('action_profile: model-specific\n')
    (root/'export-manifest.json').write_text(json.dumps(dict(files=[dict(path=name) for name in
        ('train_config.json', 'model.safetensors', 'inference.yaml')])))
    contract = dict(checkpoint=dict(path=str(root), model_sha256=hashlib.sha256(b'immutable-weights').hexdigest()))
    return root, train, contract


def test_serving_view_preserves_original_model_and_all_inference_parameters(tmp_path):
    root, train, contract = checkpoint(tmp_path)
    before = (root/'train_config.json').read_bytes()
    view = prepare_serving_checkpoint(contract, tmp_path/'generated')
    projected = json.loads((view/'train_config.json').read_text())
    removed = train['dataset_mixture']['datasets'][0].pop('dataset_class')
    assert projected == train
    assert (root/'train_config.json').read_bytes() == before
    assert (view/'model.safetensors').resolve() == root/'model.safetensors'
    audit = json.loads((view/'serving-view.json').read_text())
    assert audit['model_weights_modified'] is False
    assert audit['transformations'][0]['value'] == removed
    assert prepare_serving_checkpoint(contract, tmp_path/'generated') == view


def test_no_projection_when_training_dispatch_is_absent(tmp_path):
    root, _, contract = checkpoint(tmp_path, dispatch=False)
    view = prepare_serving_checkpoint(contract, tmp_path/'generated')
    assert (view/'train_config.json').resolve() == root/'train_config.json'


def test_cached_projection_tampering_is_rejected(tmp_path):
    _, _, contract = checkpoint(tmp_path)
    view = prepare_serving_checkpoint(contract, tmp_path/'generated')
    with (view/'train_config.json').open('a') as stream:
        stream.write(' ')
    with pytest.raises(ValueError, match='train_config changed'):
        prepare_serving_checkpoint(contract, tmp_path/'generated')


def test_raw_content_view_preserves_weights_stats_and_uses_stock_tokenizer(tmp_path):
    root, train, contract = checkpoint(tmp_path)
    (root/'export-manifest.json').unlink()
    train['policy']['language_tokenizer_path'] = 'google/paligemma-3b-pt-224'
    (root/'train_config.json').write_text(json.dumps(train))
    original = (root/'train_config.json').read_bytes()
    contract['checkpoint']['files'] = [dict(path=name, sha256=hashlib.sha256((root/name).read_bytes()).hexdigest(),
                                           size=(root/name).stat().st_size)
                                       for name in ('model.safetensors', 'train_config.json')]
    view = prepare_serving_checkpoint(contract, tmp_path/'generated')
    expected = json.loads(original)
    expected['policy'].pop('language_tokenizer_path')
    expected['dataset_mixture']['datasets'][0].pop('dataset_class')
    assert json.loads((view/'train_config.json').read_text()) == expected
    assert (root/'train_config.json').read_bytes() == original
    assert (view/'model.safetensors').resolve() == root/'model.safetensors'
    assert not (root/'export-manifest.json').exists()
    assert not (view/'export-manifest.json').exists()
