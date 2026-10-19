"""Rebuild presentation artifacts from immutable final results, without inference."""
from __future__ import annotations

import fcntl
from pathlib import Path

import yaml

from .artifacts import read_json, sha256, write_json


def rebuild(output):
    from .atomic_video import combine, export
    from .batch import publish
    from .dashboard_capture import export_dashboard
    from .result_store import artifact_manifest

    output = Path(output).resolve()
    with (output/'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest = read_json(output/'manifest.json')
        cfg = yaml.safe_load(Path(manifest['configuration']).read_text())
        if sha256(Path(manifest['configuration'])) != manifest['configuration_sha256']:
            raise ValueError('Admitted configuration changed; refusing artifact recovery')
        # Existing settled scores are authoritative; no finalize/evaluator call.
        reports = [read_json(output/'official'/f'{ep["episode_id"]:03d}.json') for ep in manifest['episodes']]
        if any(row is None or row.get('validity') != 'valid' for row in reports):
            raise ValueError('Artifact recovery requires all admitted runs to have valid settled reports')
        before = {p.name:sha256(p) for p in (output/'official').glob('*.json')}
        for ep in manifest['episodes']:
            folder = output/f'episode-{ep["episode_id"]:03d}'
            # The run-local cumulative snapshot keeps its original denominator.
            export_dashboard(output, folder, config=manifest['dashboard'])
            if cfg.get('export_video', True) and not (folder/'evaluation.mp4').exists():
                export(folder, folder, folder/'evaluation.mp4', cameras=tuple(manifest['cameras']),
                       physics_hz=cfg.get('physics_hz',60), fps=cfg.get('video_fps',15),
                       capture_hz=cfg.get('capture_hz',30), max_capture_gap_s=cfg.get('video_max_capture_gap_s',.25))
        if cfg.get('export_video', True):
            combine(output,[output/f'episode-{ep["episode_id"]:03d}'/'evaluation.mp4' for ep in manifest['episodes']])
        write_json(output/'runner-status.json',dict(read_json(output/'runner-status.json'),status='complete',
                    completed_count=len(reports)))
        summary=publish(output,manifest)
        export_dashboard(output,output,config=manifest['dashboard'])
        after={p.name:sha256(p) for p in (output/'official').glob('*.json')}
        if before != after:
            raise ValueError('Settled scores changed during artifact recovery')
        write_json(output/'export-recovery.json',dict(schema='fastsim-evaluation-export-recovery/1',
                    inference_rerun=False,scores_unchanged=True,official_sha256=after,
                    original_runtime_sources=manifest['sources'],renderer_sources={
                        name:sha256(Path(__file__).parent/name) for name in
                        ['dashboard_capture.py','dashboard_worker.py','rebuild_exports.py']},
                    mean_score=summary['mean_score'],success_rate=summary['success_rate']))
        artifact_manifest(output)
    return summary
