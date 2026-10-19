"""Finalize the same Run's recorded evidence, never an expert trajectory."""

import json
from pathlib import Path

from fastsim_plugin_mission.evaluation.snapshot_log import decode_catalog, decode_snapshot

from .artifacts import read_json, write_json
from .atomic import AtomicEvaluator


def finalize(output, specification, terminal):
    output = Path(output)
    catalog = read_json(output / "scene-catalog.json")
    if catalog is None or not (output / "state-snapshots.jsonl").is_file():
        # No physical evidence: a system startup error cannot become a model zero.
        report = dict(
            schema="atomic-task-result/2",
            sample_id=specification["sample_id"],
            final=True,
            validity="invalid",
            total_score=None,
            success=None,
            atomic_task_count=len(specification["atoms"]),
            controller_failure=False,
            actions={
                a["id"]: dict(
                    id=a["id"],
                    label=a["label"],
                    kind=a["kind"],
                    score=None,
                    success=None,
                    status="unknown",
                    validity="invalid",
                )
                for a in specification["atoms"]
            },
            evidence_errors=["no_scene_evidence"],
            runtime_status=terminal["status"],
            provenance=specification["provenance"],
        )
    else:
        engine = AtomicEvaluator(specification, decode_catalog(json.dumps(catalog)))
        with (output / "state-snapshots.jsonl").open() as stream:
            for line in stream:
                engine.update(decode_snapshot(line))
        report = engine.report(terminal)
    report.update(
        run_id=terminal.get("run_id"),
        terminal=terminal,
        evaluation_mode=terminal.get("evaluation_mode", "model_inference"),
    )
    write_json(output / "scoring-final.json", report)
    write_json(output / "scoring-live.json", report)
    from .result_store import receive_result

    receive_result(output, report)
    return report
