"""Staged local/S3 artifacts and portable batch configuration."""

from __future__ import annotations

import contextlib
import hashlib
import math
import urllib.parse
from pathlib import Path

import yaml

from .artifacts import sha256
from .atomic_spec import compile_spec
from .camera_capture import camera_map
from .dashboard_service import settings as dashboard_settings


def load_document(path):
    return yaml.safe_load(Path(path).read_text())


def resolve_artifact(value, base, cache, *, s3_endpoint=None):
    info = value if isinstance(value, dict) else {"uri": str(value)}
    uri = info.get("uri", info.get("local"))
    local = info.get("local")
    parsed = urllib.parse.urlparse(uri)
    if local is not None or parsed.scheme in ("", "file"):
        path = Path(local or urllib.parse.unquote(parsed.path))
        if not path.is_absolute():
            path = Path(base) / path
        path = path.resolve()
    elif parsed.scheme == "s3":
        path = Path(cache) / (hashlib.sha256(uri.encode()).hexdigest() + Path(parsed.path).suffix)
        if not path.exists():
            import boto3

            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(path.suffix + ".part")
            client = boto3.client("s3", endpoint_url=s3_endpoint)
            response = client.get_object(Bucket=parsed.netloc, Key=parsed.path.lstrip("/"))
            with contextlib.closing(response["Body"]) as body, temporary.open("wb") as stream:
                while chunk := body.read(1024 * 1024):
                    stream.write(chunk)
            temporary.replace(path)
    else:
        raise ValueError("Unsupported artifact URI scheme; use local, file or s3")
    if not path.is_file():
        raise FileNotFoundError(path)
    actual = sha256(path)
    if info.get("sha256") is not None and actual != info["sha256"]:
        raise ValueError("Artifact SHA256 mismatch: " + str(path))
    return path, dict(uri=uri, local=str(path), sha256=actual)


def load_config(path):
    path = Path(path).resolve()
    cfg = load_document(path)
    if cfg.get("schema") != "fastsim-evaluation-batch/1":
        raise ValueError("Expected fastsim-evaluation-batch/1")
    base = path.parent
    output = Path(cfg["output_directory"])
    cfg["output_directory"] = str((base / output).resolve())
    cfg["project"] = str((base / Path(cfg["project"])).resolve())
    cfg["config_path"] = str(path)
    cfg["config_sha256"] = sha256(path)
    cfg["cameras"] = camera_map(cfg.get("cameras", {}))
    cfg["dashboard"] = dashboard_settings(cfg.get("dashboard"))
    episodes = cfg.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        raise ValueError("episodes must be a nonempty ordered list")
    ids = []
    for episode in episodes:
        key = episode.get("id")
        if not isinstance(key, str) or not key or key in ids:
            raise ValueError("Episode ids must be unique nonempty strings")
        ids.append(key)
        if (
            type(episode.get("duration_s")) not in (int, float)
            or not math.isfinite(episode["duration_s"])
            or episode["duration_s"] <= 0
        ):
            raise ValueError("duration_s must be positive")
    return cfg


def admit(episode, cfg):
    base = Path(cfg["config_path"]).parent
    cache = Path(cfg["output_directory"]) / "cache"
    refs = {}

    def artifact(key, value):
        path, ref = resolve_artifact(value, base, cache, s3_endpoint=cfg.get("s3_endpoint"))
        refs[key] = ref
        return path

    source = artifact("source_yaml", episode["source_yaml"])
    run = artifact("run_yaml", episode["run_yaml"])
    robots = {key: artifact("robot:" + key, value) for key, value in episode.get("robot_manifests", {}).items()}
    initial = artifact("initial_snapshot", episode["initial_snapshot"]) if episode.get("initial_snapshot") else None
    if episode.get("fsr"):
        artifact("fsr", episode["fsr"])
    source_document = load_document(source)
    if episode.get("evaluation_yaml"):
        rules_path = artifact("evaluation_yaml", episode["evaluation_yaml"])
        rules = load_document(rules_path)
        if rules.get("schema") == "atomic-task-evaluation/1":
            rules = dict(atomic_tasks=rules["atoms"])
        else:
            rules = rules.get("evaluation", rules)
        if not isinstance(rules.get("atomic_tasks"), list):
            raise ValueError("evaluation_yaml must declare atomic_tasks or a compiled atomic specification")
        source_document["evaluation"] = rules
    spec = compile_spec(
        source_document,
        sample_id=episode["id"],
        duration_s=episode["duration_s"],
        robot_manifests=robots,
        grasp_overrides=cfg.get("scoring", {}).get("grasp_overrides"),
    )
    spec["provenance"] = dict(
        artifacts=refs, configuration=cfg["config_path"], configuration_sha256=cfg["config_sha256"]
    )
    return dict(
        episode,
        run_yaml=str(run),
        source_yaml=str(source),
        evaluation_yaml=str(rules_path) if episode.get("evaluation_yaml") else None,
        initial_snapshot=str(initial) if initial else None,
        specification=spec,
        provenance=refs,
    )
