"""Native serving views of verified exported checkpoints, without changing weights."""
from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import shutil
import tempfile

from .artifacts import sha256, write_json


def prepare_serving_checkpoint(contract, output_directory):
    """Drop training-only dataset dispatch in an audited, separate view.

    The original export is the verified source of model parameters. OpenTau's
    inference config parser does not need RPL's training dataset_class dispatch;
    its older pinned parser rejects that field. All remaining values and every
    weight byte stay untouched. This prepares model inputs, not scene assets.
    """
    original = Path(contract['checkpoint']['path']).resolve()
    source_config = original/'train_config.json'
    document = json.loads(source_config.read_text())
    projected = copy.deepcopy(document)
    changes = []
    destination = Path(output_directory)/'serving-checkpoint'
    for index, dataset in enumerate(projected.get('dataset_mixture', {}).get('datasets', [])):
        if 'dataset_class' in dataset:
            changes.append(dict(path=f'dataset_mixture.datasets.{index}.dataset_class',
                                operation='omit_training_only_dispatch', value=dataset.pop('dataset_class')))
    policy = projected.get('policy', {})
    if policy.get('language_tokenizer_path') == 'google/paligemma-3b-pt-224':
        changes.append(dict(path='policy.language_tokenizer_path',
            operation='omit_redundant_selector_use_identical_stock_paligemma',
            value=policy.pop('language_tokenizer_path')))
    expected = dict(schema='fastsim-rpl-serving-view/1', original=str(original),
                    original_train_config_sha256=sha256(source_config),
                    model_sha256=contract['checkpoint']['model_sha256'], transformations=changes,
                    original_checkpoint_modified=False, model_weights_modified=False)
    if destination.exists():
        audit = json.loads((destination/'serving-view.json').read_text())
        if any(audit.get(key) != value for key, value in expected.items()):
            raise ValueError('Existing serving view belongs to a different model/configuration')
        if sha256(destination/'train_config.json') != audit['serving_train_config_sha256']:
            raise ValueError('Existing serving train_config changed')
        if (destination/'model.safetensors').resolve() != (original/'model.safetensors').resolve():
            raise ValueError('Existing serving weights resolve to a different checkpoint')
        return destination
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix='.serving-', dir=destination.parent))
    try:
        manifest = original/'export-manifest.json'
        if contract['checkpoint'].get('files') is not None:
            files = contract['checkpoint']['files']
            names = {row['path'] for row in files}
            # A raw checkpoint pins its deployment content receipt rather than
            # fabricating an upstream export manifest that was never published.
            for row in files:
                relative = Path(row['path'])
                if relative.is_absolute() or '..' in relative.parts:
                    raise ValueError('Checkpoint content path leaves its root')
                source = original/relative
                if not source.is_file() or (row.get('size') is not None and source.stat().st_size != row['size']):
                    raise ValueError('Checkpoint source file changed before serving')
                # Entry resolution has verified every hash. Recheck small config
                # files here; the model is linked to the same immutable weight.
                if row['path'] != 'model.safetensors' and sha256(source) != row['sha256']:
                    raise ValueError('Checkpoint source file changed before serving')
        else:
            export = json.loads(manifest.read_text())
            names = {row['path'] for row in export['files']}
        names.update(name for name in ('export-manifest.json', 'inference.yaml', 'training_step.json',
                                      '_SUCCESS.json', 'run-manifest.json', 'run-train.json')
                     if (original/name).is_file())
        if (original/'dataset-meta').is_dir():
            names.update(str(path.relative_to(original)) for path in (original/'dataset-meta').rglob('*') if path.is_file())
        for name in sorted(names):
            relative = Path(name)
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('Checkpoint manifest path leaves its root')
            if name == 'train_config.json':
                continue
            target = temporary/relative
            target.parent.mkdir(parents=True, exist_ok=True)
            source = original/relative
            if not source.is_file():
                raise FileNotFoundError(source)
            target.symlink_to(source.resolve())
        if changes:
            (temporary/'train_config.json').write_text(json.dumps(projected, ensure_ascii=False, indent=2)+'\n')
        else:
            (temporary/'train_config.json').symlink_to(source_config)
        write_json(temporary/'serving-view.json', dict(expected,
            serving_train_config_sha256=sha256(temporary/'train_config.json'),
            serving_directory=str(destination.resolve())))
        os.replace(temporary, destination)
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)
    return destination
