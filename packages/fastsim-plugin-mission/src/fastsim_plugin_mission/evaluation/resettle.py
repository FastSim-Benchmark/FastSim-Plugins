"""Traceable terminal classification repair from the same immutable Run evidence."""
from __future__ import annotations

import fcntl
import errno
import os
import shutil
import uuid
from pathlib import Path

from .artifacts import read_json, sha256, write_json
from .atomic_finalize import finalize
from .batch import publish
from .failure_classification import controller_failure
from .result_events import audit_record

# These modules classify terminal errors or deliver artifacts; they do not
# implement the physical predicates or task extraction of the admitted Run.
REVISION_ALLOWED = frozenset({'failure_classification.py','dashboard_capture.py','batch_cli.py','batch.py'})


def _copy_evidence_file(source, target):
    # Large append-only evidence is never modified by settlement. Reports,
    # images and video are independent copies because export may replace them.
    if Path(source).suffix in {'.fsr','.jpg','.jsonl'}:
        try:
            return os.link(source,target)
        except OSError as exc:
            if exc.errno != errno.EXDEV:
                raise
    return shutil.copy2(source,target)


def resettle(source, output):
    source, output = Path(source).resolve(), Path(output).resolve()
    if output.exists() or output.is_relative_to(source):
        raise ValueError('A settlement revision requires a separate new output directory')
    with (source/'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest = read_json(source/'manifest.json')
        module = Path(__file__).parent
        for name, expected in manifest['sources'].items():
            if name not in REVISION_ALLOWED and sha256(module/name) != expected:
                raise ValueError('Physical evaluation source changed; cannot repair terminal classification: '+name)
        planned = manifest['episodes']
        if any(not (source/'official'/f'{ep["episode_id"]:03d}.json').is_file() for ep in planned):
            raise ValueError('Every admitted model run must already have ended before settlement repair')
        original_manifest_sha = sha256(source/'manifest.json')
        shutil.copytree(source, output, copy_function=_copy_evidence_file,
                        ignore=shutil.ignore_patterns('runner.lock','.renders'))
        # Mutable JSON is replaced atomically, so hardlinked evidence and the
        # original report files remain byte-for-byte intact in the source batch.
        for ep in manifest['episodes']:
            index=ep['episode_id']; old=source/f'episode-{index:03d}'; folder=output/f'episode-{index:03d}'
            original_row=read_json(source/'official'/f'{index:03d}.json')
            terminal=read_json(old/'run-result.json')
            classified=controller_failure(terminal.get('plugin_failures',[]))
            if classified is not None:
                terminal['controller_failure']=classified
            terminal['settlement_revision']=dict(source_batch_id=manifest['batch_id'],
                original_terminal_sha256=sha256(old/'run-result.json'),
                original_result_sha256=sha256(old/'evaluation-result.json'),
                reason='recognize_explicit_public_execution_failure',inference_rerun=False)
            ep['output']=str(folder)
            write_json(folder/'admission/episode.json',ep)
            superseded=folder/'superseded-scoring';superseded.mkdir(exist_ok=True)
            for name in ['evaluation-result.json','scoring-final.json','scoring-live.json','run-result.json']:
                (folder/name).rename(superseded/name)
            write_json(folder/'run-result.json',terminal)
            report=finalize(folder,ep['specification'],terminal)
            files=list((folder/'recordings').glob('*.fsr'))
            if len(files)!=1:
                raise ValueError('Settlement revision requires exactly one source Record artifact')
            write_json(folder/'record-evaluation-audit.json',audit_record(files[0],folder))
            row=dict(report,episode_id=index,run_directory=str(folder),scoring_directory=str(folder),
                     native_return_code=original_row.get('native_return_code'),settlement_revision=terminal['settlement_revision'])
            write_json(output/'official'/f'{index:03d}.json',row)
        manifest.update(batch_id=uuid.uuid4().hex,fresh_inference=False,
                        settlement_revision_of=dict(batch_id=read_json(source/'manifest.json')['batch_id'],
                            directory=str(source),manifest_sha256=original_manifest_sha),
                        settlement_sources={name:sha256(module/name) for name in ['resettle.py','failure_classification.py']})
        manifest['display']=dict(manifest.get('display',{}),title='真实模型评测 · 同次运行结算修订')
        write_json(output/'manifest.json',manifest)
        last=manifest['episodes'][-1]
        write_json(output/'runner-status.json',dict(status='export_pending',episode_id=last['episode_id'],
                    sample_id=last['id'],run_directory=last['output'],scoring_directory=last['output']))
        summary=publish(output,manifest)
        for ep in manifest['episodes']:
            write_json(Path(ep['output'])/'batch-summary-after-episode.json',publish_prefix(output,manifest,ep['episode_id']))
        write_json(output/'settlement-revision.json',dict(source_manifest_sha256=original_manifest_sha,
            source_directory=str(source),inference_rerun=False,physical_rules_unchanged=True,
            source_result_files_preserved=True,mean_score=summary['mean_score'],success_rate=summary['success_rate']))
    return str(output)


def publish_prefix(output,manifest,through):
    from .batch_statistics import aggregate

    rows=[read_json(output/'official'/f'{ep["episode_id"]:03d}.json') for ep in manifest['episodes']
          if ep['episode_id']<=through]
    summary=aggregate(manifest['samples'],manifest['specs'],rows)
    summary['controller_failure_count']=sum(row.get('controller_failure') is True for row in rows)
    return summary
