"""Run an existing model configuration with Mission's read-only atomic observer."""

from __future__ import annotations

import argparse
import asyncio
import json
import time
import traceback
from pathlib import Path

import yaml

from .._contract import PLUGIN_VERSION
from .artifacts import plain, read_json, write_json
from .atomic_finalize import finalize
from .initial_state import initialize_backend
from .observer_instance import OBSERVER_INSTANCE, OBSERVER_INSTANCES
from .time_budget import simulation_duration_cap_s, evaluation_deadline_s, simulation_terminal_status


def compile_runtime_configuration(run_yaml, project, output):
    """Core compilation stays inside evaluation's runtime I/O boundary."""
    from fastsim.config import load_project
    from .model_config import resolve_model_selectors
    from .runtime_requirements import check_model_runtime
    from .artifacts import atomic_bytes

    context = load_project(run_yaml, project_file=project)
    document = resolve_model_selectors(yaml.safe_load(Path(run_yaml).read_text()), context)
    check_model_runtime(document)
    atomic_bytes(output, yaml.safe_dump(document, sort_keys=False).encode())
    return load_project(output, project_file=project).compiler().compile_file(output)


async def run(episode_path):
    from fastsim.api import FastSimApplication, RunOutputPolicy
    from fastsim.config import load_project

    episode = read_json(episode_path)
    output = Path(episode["output"])
    output.mkdir(parents=True, exist_ok=True)
    (output / "recordings").mkdir(mode=0o700, exist_ok=True)
    spec = episode["specification"]
    cfg = yaml.safe_load(Path(episode["run_yaml"]).read_text())
    from .model_config import resolve_model_selectors

    cfg = resolve_model_selectors(cfg, load_project(episode["run_yaml"], project_file=episode["project"]))
    from .runtime_requirements import check_model_runtime

    check_model_runtime(cfg)
    # Preserve the configured model adapter, transport and action semantics.
    plugins = cfg.setdefault("plugins", {})
    plugins.pop("mission", None)
    for name in OBSERVER_INSTANCES:
        plugins.pop(name, None)
    plugins[OBSERVER_INSTANCE] = dict(
        use=f"plugin://fastsim/mission-evaluation@{PLUGIN_VERSION}",
        bindings={},
        config=dict(
            blueprint={"control_enabled": False},
            atomic_evaluation=dict(
                specification=spec,
                output_directory=str(output),
                cameras=episode["cameras"],
                physics_hz=cfg["runtime"]["physics_hz"],
                capture_hz=episode.get("capture_hz", 30),
            ),
        ),
    )
    path = output / "model-evaluation.yaml"
    path.write_text(yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True))
    terminal = dict(
        sample_id=spec["sample_id"],
        status="starting",
        sim_duration_s=0.0,
        run_id=None,
        evaluation_mode=episode.get("evaluation_mode", "model_inference"),
        max_sim_duration_s=simulation_duration_cap_s(spec),
        evaluation_deadline_s=evaluation_deadline_s(spec),
    )
    app = None
    started = time.monotonic()
    seen = set()
    try:
        plan = load_project(path, project_file=episode["project"]).compiler().compile_file(path).execution_plan
        with initialize_backend(
            episode.get("initial_snapshot"),
            static_entities=episode.get("static_entities", []),
            audit_path=output / "initial-state-restoration.json",
            render_quality=episode.get("render_quality"),
        ):
            async with FastSimApplication(
                plan,
                authority="read_only",
                planning_reads=True,
                timeout=600,
                output_policy=RunOutputPolicy(output / "recordings", integrity="structural", preserve_incomplete=True),
            ) as app:
                await asyncio.wait_for(app.start(), timeout=600)
                while time.monotonic() - started < episode.get("wall_timeout_s", 1800):
                    health = await app.snapshot()
                    state = await app.scene.state()
                    terminal.update(run_id=health.run_id, sim_duration_s=float(state.sim_time_s))
                    for event in await app.plugin_events():
                        value = plain(event)
                        key = (value["instance"], value["sequence"])
                        if key in seen:
                            continue
                        seen.add(key)
                        with (output / "plugin-events.jsonl").open("a") as stream:
                            stream.write(json.dumps(value, ensure_ascii=False) + "\n")
                    public = plain(health)
                    instances = public.get("plugins", {}).get("instances", [])
                    failures = [p for p in instances if p.get("failure")]
                    write_json(
                        output / "run-live.json",
                        dict(terminal, status="running", wall_duration_s=time.monotonic() - started),
                    )
                    if failures or str(health.state) in {"failed", "closed", "stopped"}:
                        terminal.update(status="failed", plugin_failures=failures)
                        from .failure_classification import controller_failure

                        execution_failure = controller_failure(failures)
                        if execution_failure:
                            terminal["controller_failure"] = execution_failure
                        break
                    budget_status = simulation_terminal_status(spec, state.sim_time_s)
                    if budget_status is not None:
                        await app.pause()
                        state = await app.scene.state()
                        terminal["sim_duration_s"] = float(state.sim_time_s)
                        terminal["status"] = budget_status
                        break
                    await asyncio.sleep(0.05)
                else:
                    terminal["status"] = "wall_timeout"
    except BaseException as exc:
        traceback.print_exc()
        terminal.update(status="error", error_type=type(exc).__name__, error=str(exc))
    finally:
        if app is not None:
            try:
                await app.close()
            except Exception as exc:
                terminal["close_error"] = str(exc)
        terminal["wall_duration_s"] = time.monotonic() - started
        write_json(output / "run-result.json", terminal)
    report = finalize(output, spec, terminal)
    if report["validity"] == "valid" and (output / "evaluation-events.jsonl").exists():
        from .result_events import audit_record

        recordings = list((output / "recordings").glob("*.fsr"))
        if len(recordings) != 1:
            raise ValueError("Expected one finalized Record artifact for this evaluation run")
        write_json(output / "record-evaluation-audit.json", audit_record(recordings[0], output))
    print(
        "EPISODE_FINAL",
        json.dumps(dict(score=report["total_score"], success=report["success"], status=terminal["status"])),
        flush=True,
    )
    return 0 if report["validity"] == "valid" else 2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--episode", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(asyncio.run(run(args.episode)))


if __name__ == "__main__":
    main()
