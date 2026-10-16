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
from .time_budget import MAX_SIM_DURATION_S, evaluation_deadline_s, simulation_terminal_status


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
    # Preserve the configured model adapter, transport and action semantics.
    plugins = cfg.setdefault("plugins", {})
    plugins.pop("mission", None)
    plugins["mission_evaluation"] = dict(
        use=f"plugin://fastsim/mission-evaluation@{PLUGIN_VERSION}",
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
        max_sim_duration_s=MAX_SIM_DURATION_S,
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
                        control = [p for p in failures if p.get("role") == "control_producer"]
                        if control and not any(p.get("role") == "data_consumer" for p in failures):
                            terminal["controller_failure"] = dict(
                                kind="controller_failure", source="public_plugin_runtime_snapshot", failures=control
                            )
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
