"""Execute the public ``fastsim run`` CLI and settle its same-Run evidence.

The simulator, Model Host and Record own execution. Mission only prepares its
read-only observer, requests completion at the simulation deadline, and settles
the already sealed recording after the child process exits.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

import yaml

from .._contract import PLUGIN_VERSION
from .artifacts import plain, read_json, sha256, write_json
from .atomic_finalize import finalize
from .failure_classification import controller_failure
from .observer_instance import OBSERVER_INSTANCE, OBSERVER_INSTANCES
from .time_budget import simulation_duration_cap_s, evaluation_deadline_s


def prepare_episode_run(episode):
    """Materialize the exact CLI input without starting an application."""
    from fastsim.config import load_project

    from .model_config import resolve_model_selectors
    from .runtime_requirements import check_model_runtime

    if episode.get("initial_snapshot"):
        raise ValueError(
            "fastsim run evaluation requires the initial state in the production YAML; "
            "initial_snapshot restoration is not supported by this CLI entry point"
        )
    output = Path(episode["output"]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    (output / "recordings").mkdir(mode=0o700, exist_ok=True)
    source = Path(episode["run_yaml"])
    from .native_binding import bind_runtime

    source = bind_runtime(source, episode)
    context = load_project(source, project_file=episode.get("project"))
    cfg = resolve_model_selectors(yaml.safe_load(source.read_text()), context)
    check_model_runtime(cfg)
    plugins = cfg.setdefault("plugins", {})
    plugins.pop("mission", None)
    for name in OBSERVER_INSTANCES:
        plugins.pop(name, None)
    plugins[OBSERVER_INSTANCE] = dict(
        use=f"plugin://fastsim/mission-evaluation@{PLUGIN_VERSION}",
        # This read-only observer evaluates the whole declared task, not a
        # control actor. Explicit emptiness disables Core's implicit robot
        # aliases and keeps scene/frame/geometry catalogs in the same scope.
        bindings={},
        config=dict(
            blueprint={"control_enabled": False},
            atomic_evaluation=dict(
                specification=episode["specification"],
                output_directory=str(output),
                cameras=episode.get("cameras", {}),
                physics_hz=cfg["runtime"]["physics_hz"],
                capture_hz=episode.get("capture_hz", 30),
                complete_run_at_deadline=True,
            ),
        ),
    )
    special = {atom.get("kind") for atom in episode["specification"].get("atoms", [])}
    if special & {"coffee", "place"}:
        services = ["event.publish", "run.lifecycle", "scenario.read", "scene.query"]
        if "coffee" in special:
            services.append("render.state.capture")
        if "place" in special:
            services.extend(("frame.query", "scene.geometry"))
        access = dict(services=services)
        if episode.get("cameras"):
            services.append("observations")
            # Selecting the service does not grant observation channels. With
            # explicit service access Core defaults observe to an empty scope.
            access["observe"] = sorted(set(episode["cameras"].values()))
        plugins[OBSERVER_INSTANCE]["access"] = access
    path = output / "model-evaluation.yaml"
    # Provenance can contain shared Python dicts (source and derived_from).
    # Core authoring YAML forbids anchors: copy the value tree without sharing.
    path.write_text(yaml.safe_dump(plain(cfg), sort_keys=False, allow_unicode=True))
    native_path = bind_runtime(path, episode)
    if native_path != path:
        path.write_bytes(native_path.read_bytes())
    compiled = load_project(path, project_file=episode.get("project")).compiler().compile_file(path)
    plan = compiled.execution_plan
    bindings = plain(plan.plugins)
    for name, binding in bindings.items():
        if binding.get("role") == "control_producer" and binding.get("component", {}).get("identity") not in {
            "plugin://fastsim/model",
            "plugin://fastsim/model-paused",
        }:
            raise ValueError("Model evaluation cannot run another control producer: " + name)
    if not any(
        binding.get("component", {}).get("identity") == "plugin://fastsim/record" for binding in bindings.values()
    ):
        raise ValueError("CLI model evaluation requires the unmodified Record plugin")
    identity = dict(
        schema="mission-evaluation-cli-input/1",
        plan_digest=plan.digest,
        run_yaml=str(path),
        run_yaml_sha256=sha256(path),
        plugins=bindings,
    )
    # Retain roles and component identity, not private adapter configuration.
    identity["plugins"] = {
        name: {k: value for k, value in binding.items() if k in {"role", "component"}}
        for name, binding in bindings.items()
    }
    write_json(output / "cli-input.json", identity)
    return path, identity


def command_for(path, episode):
    command = [
        sys.executable,
        "-m",
        "fastsim",
        "run",
        str(path),
        "--timeout",
        "600",
        "--output-root",
        str(Path(episode["output"]) / "recordings"),
        "--backend-output",
        "quiet",
        "--json",
    ]
    if episode.get("project"):
        command.extend(["--project", str(episode["project"])])
    # Core has already bound every native URI into this exact input file.
    # Repeating --asset-library would create a new random Run-copy path and
    # change source provenance/plan identity after the precompile. The native
    # binding receipt still identifies the immutable library and project.
    # --duration is wall time. Simulation time is owned by the observer.
    return command


def cli_document(path):
    """Find the last complete CLI JSON envelope; keep native stdout verbatim."""
    found = None
    with Path(path).open(errors="replace") as stream:
        for line in stream:
            try:
                value = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(value, dict) and type(value.get("ok")) is bool:
                found = value
    if found is None:
        raise ValueError("fastsim run exited without a complete JSON result")
    return found


def _process(command, output, timeout_s):
    interrupted = False
    forced = False
    with (
        (output / "runtime.cli.stdout.log").open("w") as stdout,
        (output / "runtime.cli.stderr.log").open("w") as stderr,
    ):
        process = subprocess.Popen(command, stdout=stdout, stderr=stderr, start_new_session=True)
        try:
            code = process.wait(timeout=timeout_s)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            interrupted = True
            os.killpg(process.pid, signal.SIGINT)
            try:
                code = process.wait(timeout=45)
            except subprocess.TimeoutExpired:
                forced = True
                os.killpg(process.pid, signal.SIGKILL)
                code = process.wait(timeout=15)
    return code, interrupted, forced


def normalize_terminal(episode, raw, identity, lifecycle, *, return_code, interrupted=False, forced=False):
    """Map public CLI/lifecycle facts to the existing atomic settlement contract."""
    output = Path(episode["output"])
    spec = episode["specification"]
    terminal = dict(
        sample_id=spec["sample_id"],
        status="error",
        run_id=None,
        sim_duration_s=0.0,
        evaluation_mode=episode.get("evaluation_mode", "model_inference"),
        max_sim_duration_s=simulation_duration_cap_s(spec),
        evaluation_deadline_s=evaluation_deadline_s(spec),
        cli_return_code=return_code,
        cli_result=raw,
        launcher="fastsim run",
    )
    if not lifecycle or not isinstance(lifecycle.get("run_id"), str):
        raise ValueError("No observer lifecycle identity was produced by this Run")
    run_id = lifecycle["run_id"]
    terminal["run_id"] = run_id
    if lifecycle.get("plan_digest") != identity["plan_digest"]:
        raise ValueError("Observer plan digest disagrees with compiled CLI input")
    if raw.get("plan_digest", identity["plan_digest"]) != identity["plan_digest"]:
        raise ValueError("CLI plan digest disagrees with compiled input")
    if raw.get("run_id", run_id) != run_id:
        raise ValueError("CLI and observer Run IDs disagree")
    last = None
    with (output / "state-snapshots.jsonl").open() as stream:
        for line in stream:
            evidence = json.loads(line)["evidence"]
            if evidence["run_id"] != run_id:
                raise ValueError("Physical snapshot belongs to another Run")
            last = evidence
    if last is None:
        raise ValueError("No same-Run physical snapshots")
    terminal["sim_duration_s"] = float(last["sim_time_s"])
    final_lifecycle = lifecycle.get("terminal_snapshot", {})
    committed = final_lifecycle.get("committed") or {}
    if committed:
        if committed.get("run_id") != run_id:
            raise ValueError("Terminal lifecycle stamp belongs to another Run")
        terminal["sim_duration_s"] = max(terminal["sim_duration_s"], float(committed["sim_time_s"]))
    terminal["physical_overshoot_s"] = max(0.0, terminal["sim_duration_s"] - evaluation_deadline_s(spec))
    terminal["scoring_cutoff_s"] = evaluation_deadline_s(spec)
    failures = []
    public_failures = raw.get("failures", [])
    for item in public_failures:
        if not item.get("fatal", True):
            continue
        # Core projects a plugin fault both as an application failure and as
        # an attributed Host failure. Only discard that exact duplicate; any
        # independent application/cleanup error still invalidates the Run.
        if item.get("source") == "application" and any(
            other.get("source") == "plugin"
            and item.get("operation") == "plugin." + str(other.get("phase"))
            and all(item.get(key) == other.get(key) for key in ("error_type", "message", "fatal"))
            for other in public_failures
        ):
            continue
        binding = identity["plugins"].get(item.get("instance"), {})
        failures.append(
            dict(
                instance=item.get("instance"),
                role=binding.get("role", "unknown"),
                failure={"error_type": item.get("error_type"), "message": item.get("message", "")},
                source=item.get("source"),
            )
        )
    terminal["plugin_failures"] = failures
    if interrupted or forced or raw.get("interrupted") or return_code < 0:
        terminal.update(status="wall_timeout" if interrupted else "error", error="CLI execution interrupted")
        return terminal
    control_failure = controller_failure(failures)
    if control_failure and all(f.get("role") == "control_producer" for f in failures):
        terminal.update(status="failed", controller_failure=control_failure)
        return terminal
    if failures:
        terminal.update(error="CLI reported a system, evaluation or unclassified model failure")
        return terminal
    request = lifecycle.get("completion_request", {})
    receipt = lifecycle.get("completion_receipt", {})
    summary = request.get("summary", {})
    completion_id = request.get("request_id")
    deadline_status = (
        "simulation_time_limit" if evaluation_deadline_s(spec) == simulation_duration_cap_s(spec) else "simulation_budget_exhausted"
    )
    known_completion = (
        completion_id == "mission-evaluation:tasks-completed"
        and request.get("outcome") == "succeeded"
        and summary.get("status") == "mission.completed"
    ) or (
        completion_id == "mission-evaluation:simulation-deadline"
        and request.get("outcome") in {"succeeded", "failed"}
        and summary.get("status") == deadline_status
    )
    expected_code = 0 if request.get("outcome") == "succeeded" else 3
    if (
        receipt.get("won") is True
        and known_completion
        and return_code == expected_code
        and raw.get("ok") is (expected_code == 0)
    ):
        terminal["status"] = summary["status"]
        terminal["completion_request"] = request
        terminal["completion_receipt"] = receipt
    else:
        terminal["error"] = "Run ended without the admitted evaluation completion or a classified controller failure"
    return terminal


def verify_record(output, terminal, identity):
    from fastsim_recording_format import FSRReader

    from .result_events import audit_record

    files = list((output / "recordings").rglob("*.fsr"))
    if len(files) != 1:
        raise ValueError("Expected exactly one finalized Record artifact for this evaluation")
    with files[0].open("rb") as stream:
        manifest = FSRReader(stream, validation="finalized").manifest
    if manifest.get("run_id") != terminal["run_id"] or manifest.get("plan_digest") != identity["plan_digest"]:
        raise ValueError("Finalized FSR identity disagrees with the CLI evaluation Run")
    audit = audit_record(files[0], output)
    write_json(output / "record-evaluation-audit.json", audit)


def run(episode_path):
    episode = read_json(episode_path)
    output = Path(episode["output"]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    terminal = dict(
        sample_id=episode["specification"]["sample_id"],
        status="error",
        run_id=None,
        sim_duration_s=0.0,
        evaluation_mode=episode.get("evaluation_mode", "model_inference"),
        launcher="fastsim run",
    )
    try:
        path, identity = prepare_episode_run(episode)
        command = command_for(path, episode)
        invocation = dict(
            schema="mission-evaluation-cli-invocation/1", argv=command, cwd=str(Path.cwd()), started_wall_s=time.time()
        )
        write_json(output / "cli-invocation.json", invocation)
        print("FASTSIM_RUN", json.dumps(command), flush=True)
        code, interrupted, forced = _process(command, output, float(episode.get("wall_timeout_s", 1800)))
        invocation.update(
            return_code=code, interrupted=interrupted, forced=forced, wall_duration_s=time.monotonic() - started
        )
        write_json(output / "cli-invocation.json", invocation)
        raw = cli_document(output / "runtime.cli.stdout.log")
        write_json(output / "run-result.raw.json", raw)
        terminal = normalize_terminal(
            episode,
            raw,
            identity,
            read_json(output / "evaluation-lifecycle.json"),
            return_code=code,
            interrupted=interrupted,
            forced=forced,
        )
        if "error" not in terminal:
            verify_record(output, terminal, identity)
    except Exception as exc:
        traceback.print_exc()
        terminal.update(status="error", error_type=type(exc).__name__, error=str(exc))
    terminal["wall_duration_s"] = time.monotonic() - started
    write_json(output / "run-result.json", terminal)
    report = finalize(output, episode["specification"], terminal)
    print(
        "EPISODE_FINAL",
        json.dumps(dict(score=report["total_score"], success=report["success"], status=terminal["status"])),
        flush=True,
    )
    return 0 if report["validity"] == "valid" else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episode", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(run(args.episode))


if __name__ == "__main__":
    main()
