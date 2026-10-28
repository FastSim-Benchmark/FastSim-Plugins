"""Ordered fresh/resumable model inference and dynamic per-atom statistics."""

from __future__ import annotations

import csv
import fcntl
import json
import subprocess
import sys
import time
from pathlib import Path

import yaml

from .artifacts import atomic_bytes, read_json, sha256, write_json
from .batch_config import admit, load_config
from .batch_statistics import aggregate


def publish(output, manifest):
    output = Path(output)
    rows = [read_json(p) for p in sorted((output / "official").glob("*.json"))]
    summary = aggregate(manifest["samples"], manifest["specs"], rows)
    from .reference_labels import compare_labels

    summary["reference_comparison"] = compare_labels(manifest.get("episodes", []), rows)
    summary["updated_wall_s"] = time.time()
    summary["controller_failure_count"] = sum(r.get("controller_failure") is True for r in rows)
    for name, fields, data in [
        (
            "episodes",
            [
                "episode_id",
                "sample_id",
                "total_score",
                "max_score",
                "atomic_task_count",
                "success_policy",
                "success",
                "validity",
                "run_id",
                "controller_failure",
                "time_limit_exceeded",
                "max_sim_duration_s",
                "evaluation_deadline_s",
            ],
            rows,
        ),
        (
            "atomic-summary",
            [
                "id",
                "label",
                "kind",
                "max_score",
                "mean_score",
                "success_rate",
                "success_count",
                "valid_completed_count",
                "unknown_count",
                "pending_count",
            ],
            list(summary["atomic_tasks"].values()),
        ),
        (
            "atomic-results",
            [
                "episode_id",
                "sample_id",
                "id",
                "label",
                "kind",
                "score",
                "max_score",
                "success",
                "validity",
                "completed_at_sim_time_s",
                "settlement_reason",
                "goal_source",
                "goal_derived",
                "placement_policy",
                "placement_grasp_binding",
                "success_basis",
                "confirmed_by_place_id",
                "placement_confirmation",
                "independent_grasp_metrics",
                "independent_grasp_evidence_errors",
            ],
            [
                dict(episode_id=r["episode_id"], sample_id=r["sample_id"], **a)
                for r in rows
                for a in r["actions"].values()
            ],
        ),
    ]:
        import io

        stream = io.StringIO(newline="")
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(
            {key: json.dumps(value, ensure_ascii=False, allow_nan=False) if isinstance(value, (dict, list))
             else value for key, value in row.items()} for row in data
        )
        atomic_bytes(output / (name + ".csv"), stream.getvalue().encode())
    write_json(output / "summary.json", summary)
    from .report import export_report

    export_report(output, summary, manifest)
    from .result_store import register_batch

    register_batch(output, manifest, summary)
    return summary


def run_batch(config_path, *, resume=False, dashboard_port=None, dashboard_enabled=None):
    cfg = load_config(config_path)
    if dashboard_port is not None:
        from .dashboard_service import settings

        cfg["dashboard"] = settings(dict(cfg["dashboard"], port=dashboard_port))
    if dashboard_enabled is not None:
        if type(dashboard_enabled) is not bool:
            raise ValueError("dashboard_enabled must be boolean")
        cfg["dashboard"] = dict(cfg["dashboard"], enabled=dashboard_enabled)
    output = Path(cfg["output_directory"])
    output.mkdir(parents=True, exist_ok=True)
    lock = (output / "runner.lock").open("w")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if cfg["dashboard"]["export_image"]:
        from .dashboard_capture import browser_executable, validate_renderer

        cfg["dashboard"]["browser_executable"] = browser_executable(cfg["dashboard"])
        validate_renderer(cfg["dashboard"])
    manifest_path = output / "manifest.json"
    if manifest_path.exists():
        if not resume:
            raise ValueError("Output already admitted; choose a new output or explicitly resume")
        manifest = read_json(manifest_path)
        if manifest["configuration_sha256"] != cfg["config_sha256"]:
            raise ValueError("Cannot resume a different configuration")
    else:
        episodes = [admit(e, cfg) for e in cfg["episodes"]]
        samples = []
        specs = {}
        for index, episode in enumerate(episodes, 1):
            episode.update(
                episode_id=index,
                output=str(output / f"episode-{index:03d}"),
                project=episode.get("project", cfg.get("project")),
                cameras=cfg["cameras"],
                capture_hz=cfg.get("capture_hz", 30),
                render_quality=cfg.get("render_quality"),
                wall_timeout_s=cfg.get("wall_timeout_s", 1800),
                evaluation_mode=cfg.get("evaluation_mode", "model_inference"),
            )
            target = Path(episode["output"])
            target.mkdir()
            (target / "admission").mkdir()
            atomic_bytes(target / "admission/source.yaml", Path(episode["source_yaml"]).read_bytes())
            if episode.get("evaluation_yaml"):
                atomic_bytes(target / "admission/evaluation-rules.yaml", Path(episode["evaluation_yaml"]).read_bytes())
            (target / "admission/evaluation-spec.yaml").write_text(
                yaml.safe_dump(episode["specification"], sort_keys=False, allow_unicode=True)
            )
            if episode["specification"].get("source_action_audit"):
                write_json(target / "admission/decomposition.json", episode["specification"]["source_action_audit"])
            write_json(target / "admission/episode.json", episode)
            if episode.get("native_binding"):
                write_json(target / "admission/native-binding.json", episode["native_binding"])
            samples.append(dict(sample_id=episode["id"], episode_id=index))
            specs[episode["id"]] = episode["specification"]
        module = Path(__file__).parent
        manifest = dict(
            batch_id=__import__("uuid").uuid4().hex,
            results_root=cfg.get("results_root", str(output.parent)),
            schema="mission-atomic-batch/1",
            samples=samples,
            specs=specs,
            episodes=episodes,
            cameras=cfg["cameras"],
            display=cfg.get("display", {}),
            dashboard=cfg["dashboard"],
            cli_overrides=({"dashboard_enabled": dashboard_enabled} if dashboard_enabled is not None else {}),
            configuration=cfg["config_path"],
            configuration_sha256=cfg["config_sha256"],
            fresh_inference=True,
            evaluation_mode=cfg.get("evaluation_mode", "model_inference"),
            trained_model_inference=cfg.get("evaluation_mode", "model_inference") == "model_inference",
            model_provenance=cfg.get("model_provenance", {}),
            software_versions=cfg.get("software_versions", {}),
            prior_imports=0,
            sources={str(p.relative_to(module)): sha256(p) for p in module.rglob("*") if p.suffix in {".py", ".html", ".yaml", ".yml"}},
            created_wall_s=time.time(),
        )
        write_json(manifest_path, manifest)
    publish(output, manifest)
    if cfg["dashboard"]["enabled"]:
        from .dashboard_service import ensure_dashboard

        service = ensure_dashboard(output, cfg["dashboard"])
        print("LIVE_DASHBOARD", service["url"], flush=True)
    status = output / "runner-status.json"
    from .rpl_runtime import ManagedRPLRuntime

    model_runtime = ManagedRPLRuntime(cfg)
    completed = None
    try:
        model_runtime.start()
        for episode in manifest["episodes"]:
            index = episode["episode_id"]
            folder = Path(episode["output"])
            official = output / "official" / f"{index:03d}.json"
            if official.exists():
                continue
            for name, digest in manifest["sources"].items():
                if sha256(Path(__file__).parent / name) != digest:
                    raise ValueError("Evaluation source changed during batch: " + name)
            if (folder / "run-result.json").exists():
                raise ValueError("Unledgered run exists; diagnose before resuming")
            write_json(
                status,
                dict(
                    status="running",
                    episode_id=index,
                    sample_id=episode["id"],
                    scoring_directory=str(folder),
                    run_directory=str(folder),
                ),
            )
            print("START", index, episode["id"], flush=True)
            with (folder / "runtime.log").open("w") as log:
                native = subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "fastsim_plugin_mission.evaluation.cli_runner",
                        "--episode",
                        str(folder / "admission/episode.json"),
                    ],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
            report = read_json(folder / "scoring-final.json")
            if report is None:
                raise RuntimeError("Episode process ended without a score report; retained for diagnosis")
            row = dict(
                report,
                episode_id=index,
                run_directory=str(folder),
                scoring_directory=str(folder),
                native_return_code=native.returncode,
            )
            write_json(official, row)
            summary = publish(output, manifest)
            write_json(folder / "batch-summary-after-episode.json", summary)
            print("SCORED", index, row["total_score"], row["success"], flush=True)
            if cfg["dashboard"]["export_image"]:
                from .dashboard_capture import export_dashboard

                export_dashboard(output, folder, config=cfg["dashboard"])
                export_dashboard(output, output, config=cfg["dashboard"])
                print("DASHBOARD_IMAGE", folder / "dashboard.png", flush=True)
            if report["validity"] != "valid":
                raise RuntimeError("System/evidence error; stopped without inventing model scores")
            if cfg.get("export_video", True):
                from .atomic_video import export

                export(
                    folder,
                    folder,
                    folder / "evaluation.mp4",
                    cameras=tuple(cfg["cameras"]),
                    physics_hz=cfg.get("physics_hz", 60),
                    fps=cfg.get("video_fps", 15),
                    capture_hz=cfg.get("capture_hz", 30),
                    max_capture_gap_s=cfg.get("video_max_capture_gap_s", 0.25),
                )
        summary = publish(output, manifest)
        if cfg.get("export_video", True):
            from .atomic_video import combine

            combine(output, [Path(e["output"]) / "evaluation.mp4" for e in manifest["episodes"]])
        write_json(status, dict(read_json(status), status="complete", completed_count=summary["completed_count"]))
        publish(output, manifest)
        if cfg["dashboard"]["export_image"]:
            from .dashboard_capture import export_dashboard

            export_dashboard(output, output, config=cfg["dashboard"])
            print("BATCH_DASHBOARD_IMAGE", output / "dashboard.png", flush=True)
        completed = summary
        return summary
    except BaseException as exc:
        write_json(status, dict(read_json(status, {}), status="stopped_for_diagnosis", error=repr(exc)))
        raise
    finally:
        try:
            model_runtime.close()
        except BaseException as exc:
            write_json(status, dict(read_json(status, {}), status="stopped_for_diagnosis", cleanup_error=repr(exc)))
            raise
        else:
            if completed is not None:
                print("BATCH_COMPLETE", completed["mean_score"], completed["success_rate"], flush=True)
        finally:
            # close() seals the service process receipt and lets its children
            # finish their logs. Hash only after those final writes. Flush the
            # success marker first because callers may journal stdout here too.
            from .result_store import artifact_manifest

            artifact_manifest(output)
