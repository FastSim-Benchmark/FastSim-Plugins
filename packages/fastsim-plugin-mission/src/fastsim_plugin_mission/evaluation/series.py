"""One canonical evaluation over independently configured model execution units.

Members remain ordinary batches, including their own immutable scoring evidence.
This module schedules or follows those batches, mirrors evidence inside a single
delivery root and remaps only collection episode metadata. It never scores a
snapshot, changes a model's seed contract or edits a member result.
"""

from __future__ import annotations

import copy
import errno
import fcntl
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import yaml

from .artifacts import atomic_bytes, read_json, sha256, write_json
from .batch import publish
from .batch_config import admit, load_config
from .batch_statistics import aggregate
from .dashboard_service import ensure_dashboard, settings

SCHEMA = "fastsim-evaluation-series/1"
_MIRROR_SIGNATURES = {}
_COPY_IDENTITIES = {}


def _operator_record(folder, run_id, plan_digest):
    """Read finalized Record evidence without changing the member artifacts."""
    from fastsim_recording_format import FSRReader

    recordings = list((folder / "recordings").rglob("*.fsr"))
    if len(recordings) != 1:
        raise ValueError("Operator stop requires exactly one finalized Record")
    recording = _inside(recordings[0], folder)
    with recording.open("rb") as stream:
        reader = FSRReader(stream, validation="finalized")
        if (reader.manifest.get("run_id") != run_id or reader.manifest.get("plan_digest") != plan_digest
                or reader.footer.gap_count != 0):
            raise ValueError("Operator stop Record identity or gap count is inconsistent")
    return dict(path=str(recording), sha256=sha256(recording), finalized=True, gap_count=0,
                run_id=run_id, plan_digest=plan_digest)


def classify_operator_stop(member, mapping, row):
    """Admit an explicit, clean user cancellation; never convert it into a score.

    The original incomplete-window result remains unknown/invalid. This receipt
    only permits collection scheduling to continue, retaining the observed
    physical prefix separately from the official score and its denominator.
    """
    folder = _inside(mapping["source_episode_directory"], member["output"])
    request_path = folder / "operator-stop-request.json"
    if not request_path.is_file():
        return None
    request = read_json(_inside(request_path, folder))
    terminal = read_json(_inside(folder / "run-result.json", folder), {})
    raw = read_json(_inside(folder / "run-result.raw.json", folder), {})
    cli = read_json(_inside(folder / "cli-input.json", folder), {})
    invocation = read_json(_inside(folder / "cli-invocation.json", folder), {})
    run_id, plan_digest = request.get("run_id"), request.get("plan_digest")
    if (request.get("schema") != "mission-operator-stop/1"
            or not isinstance(request.get("reason"), str) or not request["reason"].strip()
            or not isinstance(run_id, str) or not run_id
            or not isinstance(plan_digest, str) or not re.fullmatch(r"[0-9a-f]{64}", plan_digest)
            or cli.get("schema") != "mission-evaluation-cli-input/1"
            or cli.get("plan_digest") != plan_digest or raw.get("plan_digest") != plan_digest
            or row.get("run_id") != run_id or terminal.get("run_id") != run_id
            or row.get("sample_id") != mapping["sample_id"]
            or row.get("final") is not True or row.get("terminal") != terminal
            or row.get("validity") == "valid" or row.get("controller_failure")
            or row.get("total_score") is not None or row.get("success") is not None
            or raw.get("interrupted") is not True or raw.get("terminal_state") != "closed"
            or raw.get("ok") is not False or terminal.get("cli_return_code") != 130
            or terminal.get("status") != "error" or terminal.get("error") != "CLI execution interrupted"
            or invocation.get("schema") != "mission-evaluation-cli-invocation/1"
            or invocation.get("return_code") != 130 or invocation.get("forced") is not False
            or terminal.get("cli_result") != raw
            or terminal.get("plugin_failures") or raw.get("failures")
            or raw.get("failure") or raw.get("error")
            or (folder / "plugin-error.json").exists()
            or row.get("evidence_errors") != ["execution_did_not_complete_admitted_window"]):
        raise ValueError("Operator stop is not backed by a clean, matching native CLI interruption")
    duration, requested = terminal.get("sim_duration_s"), request.get("requested_at_sim_time_s")
    if (type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0
            or type(requested) not in (int, float) or not math.isfinite(requested)
            or requested < 0 or requested > duration + .1):
        raise ValueError("Operator stop simulation time is inconsistent")
    timeline = _inside(folder / "scoring-timeline.jsonl", folder)
    prefix = None
    for line in timeline.read_text().splitlines():
        point = json.loads(line)
        score, stamp = point.get("provisional_score"), point.get("sim_time_s")
        if (point.get("validity") == "valid" and point.get("run_id") == run_id
                and point.get("sample_id") == mapping["sample_id"] and not point.get("evidence_errors")
                and not point.get("controller_failure")
                and type(score) in (int, float) and math.isfinite(score) and 0 <= score <= 100
                and type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= stamp <= duration):
            prefix = dict(sim_time_s=stamp, provisional_score=score)
    if prefix is None or duration - prefix["sim_time_s"] > .1:
        raise ValueError("Operator stop has no valid observed physical prefix")
    record = _operator_record(folder, run_id, plan_digest)
    return dict(schema="mission-series-operator-stop/1", outcome="operator_cancelled",
                run_id=run_id, plan_digest=plan_digest, reason=request["reason"],
                request=dict(path=str(request_path), sha256=sha256(request_path)),
                terminal=dict(path=str(folder / "run-result.json"), sha256=sha256(folder / "run-result.json")),
                timeline=dict(path=str(timeline), sha256=sha256(timeline)), recording=record,
                physical_prefix=prefix, source_validity=row["validity"],
                official_score_preserved=True, counts_as_model_failure=False, counts_as_model_success=False)


def _transient(path):
    """Only published artifacts belong in the evidence mirror."""
    return (
        path.name.endswith((".part", ".partial", ".tmp", ".lock", ".incomplete"))
        or path.name.startswith((".series-", ".preparing-", ".staging-", ".record-staging-"))
        or re.search(r"\.(?:json|jsonl|ya?ml|jpe?g|png|html|mp4|fsr)\.[A-Za-z0-9_]{8}$", path.name) is not None
    )


def _spec_digest(spec):
    return hashlib.sha256(json.dumps(spec, sort_keys=True, ensure_ascii=False, allow_nan=False).encode()).hexdigest()


def load_series(path):
    path = Path(path).resolve()
    cfg = yaml.safe_load(path.read_text())
    allowed = {
        "schema",
        "output_directory",
        "members",
        "dashboard",
        "results_root",
        "display",
        "poll_interval_s",
        "export_video",
    }
    if not isinstance(cfg, dict) or cfg.get("schema") != SCHEMA or set(cfg) - allowed:
        raise ValueError("Expected fastsim-evaluation-series/1 with supported fields")
    cfg = copy.deepcopy(cfg)
    cfg["output_directory"] = str((path.parent / Path(cfg["output_directory"])).resolve())
    cfg["results_root"] = str(
        (path.parent / Path(cfg.get("results_root", Path(cfg["output_directory"]).parent))).resolve()
    )
    members = cfg.get("members")
    if not isinstance(members, list) or not members:
        raise ValueError("A series needs a nonempty ordered members list")
    seen = set()
    for member in members:
        if not isinstance(member, dict) or set(member) != {"config"}:
            raise ValueError("Each series member requires exactly a standard batch config")
        member["config"] = str((path.parent / Path(member["config"])).resolve())
        if member["config"] in seen:
            raise ValueError("Duplicate series member configuration")
        seen.add(member["config"])
    cfg["dashboard"] = settings(cfg.get("dashboard"))
    if type(cfg.get("export_video", True)) is not bool:
        raise ValueError("export_video must be boolean")
    cfg.setdefault("export_video", True)
    cfg["config_path"], cfg["config_sha256"] = str(path), sha256(path)
    poll = cfg.get("poll_interval_s", 0.5)
    if type(poll) not in (int, float) or not 0.05 <= poll <= 60:
        raise ValueError("poll_interval_s must be between 0.05 and 60")
    cfg["poll_interval_s"] = poll
    return cfg


def _inside(path, root):
    path, root = Path(path), Path(root).resolve()
    if path.is_symlink() or not path.resolve().is_relative_to(root):
        raise ValueError("Series evidence path escapes its declared member directory")
    return path.resolve()


def _member_admission(config):
    """An active batch's generated runtime must never be rebuilt by adoption."""
    path = Path(config)
    raw = yaml.safe_load(path.read_text())
    if not isinstance(raw, dict) or raw.get("schema") != "fastsim-evaluation-batch/1":
        raise ValueError("Series members must be standard evaluation batches")
    if raw.get("evaluation_mode", "model_inference") != "model_inference":
        raise ValueError(
            "Series supports real model_inference members only; replay/mock results are not model inference"
        )
    output = (path.parent / Path(raw["output_directory"])).resolve()
    previous = read_json(output / "manifest.json")
    if previous is None:
        cfg = load_config(path)
        episodes = [admit(episode, cfg) for episode in cfg["episodes"]]
        return cfg, output, episodes
    if previous.get("configuration_sha256") != sha256(path):
        raise ValueError("Existing series member belongs to a different configuration")
    if (
        previous.get("evaluation_mode", "model_inference") != "model_inference"
        or previous.get("trained_model_inference") is False
    ):
        raise ValueError("Series supports real model_inference member manifests only")
    episodes = copy.deepcopy(previous["episodes"])
    declared = [item["id"] for item in raw["episodes"]]
    if declared != [item["id"] for item in episodes] or len(set(declared)) != len(episodes):
        raise ValueError("Existing member episode registry differs from its config")
    for episode in episodes:
        folder = _inside(episode["output"], output)
        frozen = yaml.safe_load((folder / "admission/evaluation-spec.yaml").read_text())
        spec = previous["specs"][episode["id"]]
        if _spec_digest(frozen) != _spec_digest(spec) or _spec_digest(episode["specification"]) != _spec_digest(spec):
            raise ValueError("Existing member admission specification differs from its manifest")
        expected_source = spec.get("provenance", {}).get("artifacts", {}).get("source_yaml", {}).get("sha256")
        if expected_source is not None and sha256(folder / "admission/source.yaml") != expected_source:
            raise ValueError("Existing member source YAML differs from admitted source SHA256")
    cfg = dict(
        raw, cameras=previous.get("cameras", {}), evaluation_mode=previous.get("evaluation_mode", "model_inference")
    )
    return cfg, output, episodes


def prepare_series(path):
    cfg = load_series(path)
    output = Path(cfg["output_directory"])
    output.mkdir(parents=True, exist_ok=True)
    existing = read_json(output / "manifest.json")
    if existing is not None:
        if existing.get("series_schema") != SCHEMA or existing.get("configuration_sha256") != cfg["config_sha256"]:
            raise ValueError("Series output already belongs to another configuration")
        return existing
    samples, specs, episodes, members, seen_outputs = [], {}, [], [], set()
    cameras = None
    for member in cfg["members"]:
        child, child_output, admitted = _member_admission(member["config"])
        if (
            child_output == output
            or child_output in seen_outputs
            or output.is_relative_to(child_output)
            or child_output.is_relative_to(output)
        ):
            raise ValueError("Series and member output directories must be distinct and non-nested")
        seen_outputs.add(child_output)
        if cameras is None:
            cameras = child.get("cameras", {})
        elif cameras != child.get("cameras", {}):
            raise ValueError("Series members must expose the same named camera channels")
        mappings = []
        for local_id, episode in enumerate(admitted, 1):
            sample = episode["id"]
            if sample in specs:
                raise ValueError("Series sample ids must be unique across members")
            parent_id = len(episodes) + 1
            destination = output / f"episode-{parent_id:03d}"
            original_id = episode.get("episode_id", local_id)
            if (
                type(original_id) is not int
                or original_id <= 0
                or any(m["member_episode_id"] == original_id for m in mappings)
            ):
                raise ValueError("Member episode ids must be unique positive integers")
            source = _inside(episode.get("output", child_output / f"episode-{original_id:03d}"), child_output)
            spec = episode["specification"]
            mapping = dict(
                parent_episode_id=parent_id,
                member_episode_id=original_id,
                sample_id=sample,
                source_episode_directory=str(source),
                specification_sha256=_spec_digest(spec),
            )
            mappings.append(mapping)
            specs[sample] = spec
            samples.append(dict(sample_id=sample, episode_id=parent_id))
            canonical = dict(
                episode,
                episode_id=parent_id,
                output=str(destination),
                member_episode_id=original_id,
                member_output=str(child_output),
                source_episode_directory=str(source),
            )
            episodes.append(canonical)
            destination.mkdir(exist_ok=True)
            admission = destination / "admission"
            admission.mkdir(exist_ok=True)
            atomic_bytes(
                admission / "evaluation-spec.yaml", yaml.safe_dump(spec, sort_keys=False, allow_unicode=True).encode()
            )
            if episode.get("source_yaml") and Path(episode["source_yaml"]).is_file():
                atomic_bytes(admission / "source.yaml", Path(episode["source_yaml"]).read_bytes())
            write_json(admission / "episode.json", canonical)
        members.append(
            dict(
                config=member["config"],
                config_sha256=sha256(member["config"]),
                output=str(child_output),
                episode_mappings=mappings,
            )
        )
    # Validate all ten specifications and their aggregation compatibility before
    # starting or attaching to the first execution unit.
    aggregate(samples, specs, [])
    module = Path(__file__).parent
    manifest = dict(
        schema="mission-atomic-batch/1",
        series_schema=SCHEMA,
        batch_id=uuid.uuid4().hex,
        results_root=cfg["results_root"],
        configuration=cfg["config_path"],
        configuration_sha256=cfg["config_sha256"],
        samples=samples,
        specs=specs,
        episodes=episodes,
        series_members=members,
        cameras=cameras or {},
        dashboard=cfg["dashboard"],
        display=cfg.get("display", {}),
        evaluation_mode="model_inference",
        trained_model_inference=True,
        fresh_inference=True,
        prior_imports=0,
        provenance=dict(
            policy="member physical scoring retained; only canonical episode metadata is remapped",
            inference_execution_units="separate homogeneous RPL seed contracts; one canonical collection",
        ),
        sources={
            str(p.relative_to(module)): sha256(p)
            for p in module.rglob("*")
            if p.suffix in {".py", ".html", ".yaml", ".yml"}
        },
        created_wall_s=time.time(),
    )
    write_json(output / "manifest.json", manifest)
    return manifest


def _member_running(output):
    path = Path(output) / "runner.lock"
    if not path.exists():
        return False
    with path.open("r") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        return False


def _mirror_file(source, target, *, copy_only=False):
    if _transient(source):
        return
    try:
        return _mirror_published_file(source, target, copy_only=copy_only)
    except FileNotFoundError:
        # A source atomic-write temporary or just-replaced file can disappear
        # between directory enumeration/stat/link. Retry on the next poll;
        # permission failures and other I/O errors still stop for diagnosis.
        return


def _mirror_published_file(source, target, *, copy_only=False):
    if source.is_symlink() or target.is_symlink() or any(parent.is_symlink() for parent in target.parents):
        raise ValueError("Series evidence mirror accepts only regular files, never symlinks")
    if not source.is_file():
        if not source.exists():
            return
        raise ValueError("Series evidence mirror accepts only regular files")
    target.parent.mkdir(parents=True, exist_ok=True)
    before = source.stat()
    if target.is_file():
        after = target.stat()
        shared = (before.st_dev, before.st_ino) == (after.st_dev, after.st_ino)
        if shared and not copy_only:
            return
        identity = (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns)
        if not shared and _COPY_IDENTITIES.get(str(target)) == (identity, (after.st_ino, after.st_size, after.st_mtime_ns)):
            return
    temporary = target.with_name(".series-" + uuid.uuid4().hex)
    try:
        try:
            if copy_only:
                import shutil
                shutil.copy2(source, temporary)
            else:
                os.link(source, temporary)
        except OSError as error:
            if error.errno != errno.EXDEV:
                raise
            import shutil

            shutil.copy2(source, temporary)
        os.replace(temporary, target)
        after = target.stat()
        _COPY_IDENTITIES[str(target)] = (
            (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns),
            (after.st_ino, after.st_size, after.st_mtime_ns),
        )
    finally:
        temporary.unlink(missing_ok=True)


def _mirror_tree(source, target, *, episode=False):
    if not source.exists():
        return
    if source.is_symlink() or target.is_symlink():
        raise ValueError("Series cannot mirror a symlink directory")
    for path in source.rglob("*"):
        if _transient(path) or any(
            _transient(parent) for parent in path.relative_to(source).parents if str(parent) != "."
        ):
            continue
        if path.is_symlink():
            raise ValueError("Series cannot mirror symlink evidence")
        if path.is_file():
            relative = path.relative_to(source)
            record_artifact = "recordings" in relative.parts or path.suffix.lower() == ".fsr"
            if episode and record_artifact and not (source / "run-result.json").is_file():
                # Core publishes final names before its final staging-identity
                # checks have returned. Even a final-looking FSR must not gain
                # a second link during that commit window.
                continue
            # Preserve child display artifacts for audit without overwriting
            # the parent's canonical admission or its cumulative snapshots.
            protected = {
                "admission/episode.json",
                "batch-summary-after-episode.json",
                "dashboard.png",
                "dashboard.html",
                "dashboard-image.json",
                "evaluation.mp4",
                "evaluation.json",
            }
            destination = target / (
                Path("source-artifacts") / relative if episode and str(relative) in protected else relative
            )
            _mirror_file(path, destination, copy_only=record_artifact)


def _mirror_episode(source, target, member_output):
    if not source.exists():
        return
    signature = []
    for path in source.iterdir():
        if _transient(path):
            continue
        try:
            item = path.stat()
            if path.is_file():
                signature.append((path.name, item.st_ino, item.st_size, item.st_mtime_ns))
        except FileNotFoundError:
            continue
    generated = Path(member_output) / "generated-rpl"
    names = ("contract.json", "service.yaml", "deployment.yaml", "processes.json", "native.log", "sdk.log")
    for name in names:
        try:
            item = (generated / name).stat()
            signature.append((str(generated / name), item.st_size, item.st_mtime_ns))
        except FileNotFoundError:
            continue
    key = (str(source), str(target))
    if _MIRROR_SIGNATURES.get(key) == signature:
        return
    _mirror_tree(source, target, episode=True)
    for name in names:
        if (generated / name).exists():
            _mirror_file(generated / name, target / "inference" / name)
    _mirror_tree(generated / "sdk-audit", target / "inference/sdk-audit")
    # serving-checkpoint/cache/weights are deliberately not part of evidence.
    _MIRROR_SIGNATURES[key] = signature


def sync_series(output, manifest):
    output = Path(output).resolve()
    active = None
    added = []
    for member_index, member in enumerate(manifest["series_members"]):
        member_output = Path(member["output"])
        if sha256(member["config"]) != member["config_sha256"]:
            raise ValueError("Series member configuration changed")
        child_manifest = read_json(member_output / "manifest.json")
        if child_manifest is not None and child_manifest.get("configuration_sha256") != member["config_sha256"]:
            raise ValueError("Member output belongs to a different configuration")
        if child_manifest is not None and (
            child_manifest.get("evaluation_mode", "model_inference") != "model_inference"
            or child_manifest.get("trained_model_inference") is False
        ):
            raise ValueError("Series member changed its real model_inference identity")
        runner = read_json(member_output / "runner-status.json", {})
        loading = _member_running(member_output) and runner.get("status") not in {"running", "exporting"}
        loading_selected = False
        for mapping in member["episode_mappings"]:
            parent_id, local_id = mapping["parent_episode_id"], mapping["member_episode_id"]
            target = output / f"episode-{parent_id:03d}"
            source = _inside(mapping["source_episode_directory"], member_output)
            if child_manifest is not None:
                actual = child_manifest["specs"][mapping["sample_id"]]
                if _spec_digest(actual) != mapping["specification_sha256"]:
                    raise ValueError("Member live/final specification changed from series admission")
            _mirror_episode(source, target, member_output)
            report = member_output / "official" / f"{local_id:03d}.json"
            destination = output / "official" / f"{parent_id:03d}.json"
            if report.is_file():
                row = read_json(report)
                if (
                    row.get("sample_id") != mapping["sample_id"]
                    or row.get("episode_id") != local_id
                    or not row.get("final")
                ):
                    raise ValueError("Member official result identity is inconsistent")
                prior = read_json(destination)
                digest = sha256(report)
                if prior is not None and prior.get("source_report", {}).get("sha256") != digest:
                    raise ValueError("Previously imported member official result changed")
                operator_stop = None
                if row.get("validity") != "valid" and not (prior or {}).get("operator_stop"):
                    operator_stop = classify_operator_stop(member, mapping, row)
                if prior is not None and operator_stop is not None:
                    # Parent-only scheduling annotation, including when the raw
                    # unknown result was already imported before the receipt.
                    prior["operator_stop"] = operator_stop
                    write_json(destination, prior)
                    added.append(target)
                if prior is None:
                    raw_mirror = target / "source-artifacts/official-result.json"
                    _mirror_file(report, raw_mirror)
                    row.update(
                        episode_id=parent_id,
                        member_episode_id=local_id,
                        member_output=str(member_output),
                        run_directory=str(target),
                        scoring_directory=str(target),
                        source_report=dict(path=str(report), sha256=digest, mirror_path=str(raw_mirror)),
                    )
                    if operator_stop is not None:
                        row["operator_stop"] = operator_stop
                    write_json(destination, row)
                    write_json(
                        target / "series-source.json",
                        dict(
                            mapping,
                            member_output=str(member_output),
                            source_report=dict(path=str(report), sha256=digest),
                        ),
                    )
                    # The snapshot belongs to this collection (e.g. 2/10), not
                    # the child model-service unit's 1/1 dashboard.
                    write_json(target / "batch-summary-after-episode.json", publish(output, manifest))
                    added.append(target)
            if runner.get("episode_id") == local_id and runner.get("status") in {"running", "exporting"}:
                active = dict(
                    member_output=str(member_output),
                    member_index=member_index,
                    episode_id=parent_id,
                    sample_id=mapping["sample_id"],
                    scoring_directory=str(target),
                    run_directory=str(target),
                    child_runner=runner,
                )
            elif loading and not loading_selected and not destination.exists():
                active = dict(
                    member_output=str(member_output),
                    member_index=member_index,
                    episode_id=parent_id,
                    sample_id=mapping["sample_id"],
                    scoring_directory=str(target),
                    run_directory=str(target),
                    child_runner=dict(status="preparing", phase="loading_model_runtime"),
                )
                loading_selected = True
    summary = (
        publish(output, manifest)
        if added or not (output / "summary.json").is_file()
        else read_json(output / "summary.json")
    )
    if active is not None:
        write_json(
            output / "runner-status.json", dict(active, status="running", completed_count=summary["completed_count"])
        )
    elif summary["episodes"]:
        last = max(summary["episodes"], key=lambda row: row["episode_id"])
        folder = output / f"episode-{last['episode_id']:03d}"
        write_json(
            output / "runner-status.json",
            dict(
                status="complete" if summary["execution_complete"] else "running",
                episode_id=last["episode_id"],
                sample_id=last["sample_id"],
                scoring_directory=str(folder),
                run_directory=str(folder),
                completed_count=summary["completed_count"],
            ),
        )
    if manifest.get("dashboard", {}).get("export_image", False):
        from .dashboard_capture import export_dashboard

        for folder in added:
            export_dashboard(output, folder, config=manifest["dashboard"])
    return summary, active


def _finish_mirror(output, manifest):
    for member in manifest["series_members"]:
        for mapping in member["episode_mappings"]:
            folder = Path(output) / f"episode-{mapping['parent_episode_id']:03d}"
            sources = []
            for path in folder.rglob("*"):
                if path.is_file() and path.name != "series-mirror-receipt.json":
                    relative = path.relative_to(folder)
                    if str(relative) in {
                        "admission/episode.json",
                        "batch-summary-after-episode.json",
                        "dashboard.png",
                        "dashboard.html",
                        "dashboard-image.json",
                        "evaluation.mp4",
                        "evaluation.json",
                    }:
                        continue
                    if relative.parts[0] == "inference":
                        original = Path(member["output"]) / "generated-rpl" / Path(*relative.parts[1:])
                    elif relative.parts[0] == "source-artifacts":
                        original = (
                            Path(member["output"]) / "official" / f"{mapping['member_episode_id']:03d}.json"
                            if relative.name == "official-result.json"
                            else Path(mapping["source_episode_directory"]) / Path(*relative.parts[1:])
                        )
                    else:
                        original = Path(mapping["source_episode_directory"]) / relative
                    if original.is_file():
                        sources.append(
                            dict(
                                path=str(relative), source=str(original), sha256=sha256(path), bytes=path.stat().st_size
                            )
                        )
            write_json(
                folder / "series-mirror-receipt.json",
                dict(
                    schema="mission-series-evidence-mirror/1",
                    source_episode=mapping["source_episode_directory"],
                    files=sources,
                    source_files_modified=False,
                ),
            )


def _export_series_episode(output, manifest, member, mapping):
    from .atomic_video import export

    folder = Path(output) / f"episode-{mapping['parent_episode_id']:03d}"
    destination = folder / "evaluation.mp4"
    summary_sha = sha256(folder / "batch-summary-after-episode.json")
    score_sha = sha256(folder / "scoring-final.json")
    previous = read_json(folder / "evaluation.json", {})
    if (destination.is_file() and previous.get("cumulative_summary_sha256") == summary_sha
            and previous.get("scoring_report_sha256") == score_sha
            and previous.get("sha256") == sha256(destination)):
        return destination
    original = yaml.safe_load(Path(member["config"]).read_text())
    temporary = folder / (".series-evaluation-" + uuid.uuid4().hex + ".mp4")
    try:
        audit = export(folder, folder, temporary, cameras=tuple(manifest.get("cameras", {})) or None,
                       physics_hz=original.get("physics_hz", 60), fps=original.get("video_fps", 15),
                       capture_hz=original.get("capture_hz", 30),
                       max_capture_gap_s=original.get("video_max_capture_gap_s", .25))
        os.replace(temporary, destination)
        cumulative = read_json(folder / "batch-summary-after-episode.json")
        audit.update(output=str(destination), collection_hud_source="parent_cumulative_snapshot",
                     planned_count=cumulative["planned_count"], completed_count=cumulative["completed_count"],
                     cumulative_summary_sha256=summary_sha, scoring_report_sha256=score_sha)
        write_json(folder / "evaluation.json", audit)
    finally:
        temporary.unlink(missing_ok=True)
        temporary.with_suffix(".json").unlink(missing_ok=True)
        temporary.with_name(temporary.stem + ".raw.mp4").unlink(missing_ok=True)
    return destination


def _canonical_prefix_snapshots(output, manifest):
    """Arrival order can differ after retries; presentation follows sample order."""
    rows = []
    for episode in sorted(manifest["episodes"], key=lambda item: item["episode_id"]):
        index = episode["episode_id"]
        rows.append(read_json(Path(output) / "official" / f"{index:03d}.json"))
        prefix = aggregate(manifest["samples"], manifest["specs"], rows)
        prefix["controller_failure_count"] = sum(row.get("controller_failure") is True for row in rows)
        write_json(Path(output) / f"episode-{index:03d}/batch-summary-after-episode.json", prefix)


class _ReadyVideos:
    """One CPU export worker keeps the live mirror and inference scheduler responsive."""
    def __init__(self, output, manifest):
        self.output, self.manifest = Path(output), manifest
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mission-series-video")
        self.jobs = {}

    def tick(self):
        for future in self.jobs.values():
            if future.done():
                future.result()
        ready = []
        for member in self.manifest["series_members"]:
            if _member_running(member["output"]):
                continue
            for mapping in member["episode_mappings"]:
                folder = self.output / f"episode-{mapping['parent_episode_id']:03d}"
                raw_video = Path(mapping["source_episode_directory"]) / "evaluation.mp4"
                if not all(path.is_file() for path in (raw_video, folder / "scoring-final.json",
                                                       folder / "batch-summary-after-episode.json")):
                    continue
                key = (mapping["parent_episode_id"], sha256(folder / "scoring-final.json"),
                       sha256(folder / "batch-summary-after-episode.json"))
                if key not in self.jobs:
                    ready.append((folder.joinpath("evaluation.mp4").is_file(), mapping["parent_episode_id"],
                                  key, member, mapping))
        for _, _, key, member, mapping in sorted(ready, key=lambda item: item[:2]):
            self.jobs[key] = self.pool.submit(_export_series_episode, self.output, self.manifest, member, mapping)

    def finish(self):
        self.tick()
        for future in self.jobs.values():
            future.result()
        self.pool.shutdown(wait=True)


def _export_series_videos(output, manifest):
    from .atomic_video import combine

    return combine(Path(output), [_export_series_episode(output, manifest, member, mapping)
                   for member in manifest["series_members"] for mapping in member["episode_mappings"]])


def run_series(path, *, resume=False, poll_interval_s=None):
    cfg = load_series(path)
    output = Path(cfg["output_directory"])
    output.mkdir(parents=True, exist_ok=True)
    with (output / "runner.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if (output / "manifest.json").exists() and not resume:
            raise ValueError("Series already admitted; use --resume")
        manifest = prepare_series(path)
        summary, _ = sync_series(output, manifest)
        if cfg["dashboard"]["enabled"]:
            service = ensure_dashboard(
                output,
                cfg["dashboard"],
                adopt_member_outputs=[member["output"] for member in manifest["series_members"]],
            )
            print("LIVE_DASHBOARD", service["url"], flush=True)
        owned = None
        cancel_owned = False
        videos = _ReadyVideos(output, manifest) if cfg["export_video"] else None
        interval = cfg["poll_interval_s"] if poll_interval_s is None else poll_interval_s
        try:
            if videos is not None:
                videos.tick()
            # A resumed collection may have an active later member while an
            # earlier retry is pending. Follow it before opening another GPU
            # model service, then return to canonical pending-member order.
            while any(_member_running(member["output"]) for member in manifest["series_members"]):
                summary, _ = sync_series(output, manifest)
                if videos is not None:
                    videos.tick()
                time.sleep(interval)
            for member in manifest["series_members"]:
                for name, digest in manifest.get("sources", {}).items():
                    if sha256(Path(__file__).parent / name) != digest:
                        raise ValueError("Evaluation source changed during series: " + name)
                child_output = Path(member["output"])
                if sha256(member["config"]) != member["config_sha256"]:
                    raise ValueError("Series member configuration changed")
                expected = [
                    child_output / "official" / f"{m['member_episode_id']:03d}.json" for m in member["episode_mappings"]
                ]
                process, log = None, None
                if not _member_running(child_output) and not all(p.is_file() for p in expected):
                    if (child_output / "manifest.json").exists():
                        raise RuntimeError(
                            "Incomplete member has no active owner; retained for diagnosis without replay"
                        )
                    child_output.mkdir(parents=True, exist_ok=True)
                    log = (child_output / "series-launch.log").open("a")
                    command = [
                        sys.executable,
                        "-m",
                        "fastsim_plugin_mission.evaluation.batch_cli",
                        "run",
                        member["config"],
                        "--no-dashboard",
                    ]
                    process = owned = subprocess.Popen(
                        command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
                    )
                    write_json(
                        output / "series-launch.json",
                        dict(
                            command=command, pid=process.pid, member_output=str(child_output), wall_time_s=time.time()
                        ),
                    )
                while True:
                    summary, _ = sync_series(output, manifest)
                    if videos is not None:
                        videos.tick()
                    finished = all(p.is_file() for p in expected)
                    running = _member_running(child_output)
                    if finished and not running and (process is None or process.poll() is not None):
                        break
                    if process is not None and process.poll() is not None:
                        raise RuntimeError("Member process exited without complete evidence; see series-launch.log")
                    if process is None and not running and not finished:
                        raise RuntimeError("Adopted member stopped without complete evidence")
                    time.sleep(interval)
                if log is not None:
                    log.close()
                owned = None
                rows = [read_json(p) for p in expected]
                for mapping, row in zip(member["episode_mappings"], rows):
                    if row["validity"] != "valid" and classify_operator_stop(member, mapping, row) is None:
                        raise RuntimeError("Member evidence is unknown; retained without inventing a model score")
            summary, _ = sync_series(output, manifest)
            if videos is not None:
                videos.finish()
            _canonical_prefix_snapshots(output, manifest)
            _finish_mirror(output, manifest)
            if cfg["export_video"]:
                _export_series_videos(output, manifest)
            summary = publish(output, manifest)
            if cfg["dashboard"]["export_image"]:
                from .dashboard_capture import export_dashboard

                export_dashboard(output, output, config=cfg["dashboard"])
            print("SERIES_COMPLETE", summary["mean_score"], summary["success_rate"], flush=True)
            return summary
        except BaseException as error:
            # A display/mirror/export fault must not destroy the physical run.
            # Leave the independently owned batch alive so --resume can follow
            # its lock and evidence. Only an explicit user interrupt cancels it.
            cancel_owned = isinstance(error, KeyboardInterrupt)
            write_json(
                output / "runner-status.json",
                dict(read_json(output / "runner-status.json", {}), status="stopped_for_diagnosis", error=repr(error)),
            )
            raise
        finally:
            if videos is not None:
                videos.pool.shutdown(wait=False, cancel_futures=True)
            if cancel_owned and owned is not None and owned.poll() is None:
                os.killpg(owned.pid, signal.SIGINT)
                try:
                    owned.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(owned.pid, signal.SIGKILL)
                    owned.wait(timeout=5)
