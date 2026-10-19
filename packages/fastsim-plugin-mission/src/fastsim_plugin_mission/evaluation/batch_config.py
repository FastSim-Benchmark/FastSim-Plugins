"""Staged local/S3 artifacts and portable batch configuration."""

from __future__ import annotations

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


def resolve_artifact(value, base, cache, *, s3_endpoint=None, connection=None):
    info = value if isinstance(value, dict) else {"uri": str(value)}
    uri = info.get("uri", info.get("local"))
    from .oss import pinned_digest

    expected = pinned_digest(uri, info.get("sha256"))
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
            from .oss import download, make_client

            options = dict(connection or {})
            if s3_endpoint is not None:
                options.setdefault("endpoint_url", s3_endpoint)
            download(make_client(options), uri, path, expected_sha256=expected)
    else:
        raise ValueError("Unsupported artifact URI scheme; use local, file or s3")
    if not path.is_file():
        raise FileNotFoundError(path)
    actual = sha256(path)
    if expected is not None and actual != expected:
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
    if cfg.get("project"):
        cfg["project"] = str((base / Path(cfg["project"])).resolve())
    elif not cfg.get("asset_source"):
        raise ValueError("Provide asset_source for OSS preparation or an explicit prepared project")
    if cfg.get("results_root"):
        cfg["results_root"] = str((base / Path(cfg["results_root"])).resolve())
    if cfg.get("asset_root"):
        cfg["asset_root"] = str((base / Path(cfg["asset_root"])).resolve())
    if cfg.get("model_deployment"):
        connection = dict(cfg.get("asset_source", {}).get("connection", cfg.get("oss", {})))
        if connection.get("credentials_file"):
            connection["credentials_file"] = str((base / Path(connection["credentials_file"]).expanduser()).resolve())
        model_path, reference = resolve_artifact(cfg["model_deployment"], base, Path(cfg["output_directory"]) / "cache",
                                                 s3_endpoint=cfg.get("s3_endpoint"), connection=connection)
        deployment = load_document(model_path)
        fields = {"model_plugin", "runtime_overrides", "sensor_definitions", "cameras", "model_provenance"}
        if deployment.get("schema") != "fastsim-model-evaluation-deployment/1" or "model_plugin" not in deployment:
            raise ValueError("model_deployment must use fastsim-model-evaluation-deployment/1 and declare model_plugin")
        if set(deployment) - fields - {"schema"}:
            raise ValueError("Unknown model_deployment fields")
        for key in fields & set(deployment):
            if key in cfg and cfg[key] != deployment[key]:
                raise ValueError("Conflicting batch/model_deployment field: " + key)
            cfg[key] = deployment[key]
        cfg["model_provenance"] = dict(cfg.get("model_provenance", {}), deployment=reference)
    cfg["config_path"] = str(path)
    cfg["config_sha256"] = sha256(path)
    cfg["cameras"] = camera_map(cfg.get("cameras", {}))
    cfg.setdefault("scoring", {}).setdefault("grasp_overrides", {}).setdefault("position_tolerance_m", 0.003)
    cfg["dashboard"] = dashboard_settings(cfg.get("dashboard"))
    episodes = cfg.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        raise ValueError("episodes must be a nonempty ordered list")
    ids = []
    for episode in episodes:
        episode.setdefault("duration_s", 300)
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
    cfg = dict(cfg)
    base = Path(cfg["config_path"]).parent
    cache = Path(cfg["output_directory"]) / "cache"
    refs = {}

    def artifact(key, value):
        connection = dict(cfg.get("asset_source", {}).get("connection", cfg.get("oss", {})))
        if connection.get("credentials_file"):
            connection["credentials_file"] = str((base / Path(connection["credentials_file"]).expanduser()).resolve())
        path, ref = resolve_artifact(value, base, cache, s3_endpoint=cfg.get("s3_endpoint"), connection=connection)
        refs[key] = ref
        return path

    source = artifact("source_yaml", episode["source_yaml"])
    initial = artifact("initial_snapshot", episode["initial_snapshot"]) if episode.get("initial_snapshot") else None
    if episode.get("fsr"):
        artifact("fsr", episode["fsr"])
    source_document = load_document(source)
    prepared = {}
    if cfg.get("asset_source"):
        from .asset_prepare import prepare_assets

        prepared = prepare_assets(source_document, refs["source_yaml"], cfg, episode)
        cfg.update(asset_root=prepared["asset_root"], project=prepared["project"])
        robots = prepared["robot_manifests"]
        for key, value in episode.get("robot_manifests", {}).items():
            supplied = artifact("robot:" + key, value)
            if key not in robots or sha256(supplied) != sha256(robots[key]):
                raise ValueError("Robot manifest override differs from the selected OSS release: " + key)
        for key, path in robots.items():
            refs["robot:" + key] = dict(local=str(path), sha256=sha256(path),
                                       prepared_by=prepared["asset_preparation"])
        refs["asset_preparation"] = dict(local=prepared["asset_preparation"],
                                          sha256=prepared["asset_preparation_sha256"])
    else:
        robots = {key: artifact("robot:" + key, value) for key, value in episode.get("robot_manifests", {}).items()}
    if episode.get("run_yaml"):
        run = artifact("run_yaml", episode["run_yaml"])
    else:
        from .production import model_run

        # Keep the downloaded production document byte-for-byte in admission.
        run = model_run(source_document, cfg, cache / "derived" / (sha256(source) + "-model.yaml"))
        refs["run_yaml"] = dict(uri=str(run), local=str(run), sha256=sha256(run), derived_from=refs["source_yaml"])
    if episode.get("evaluation_yaml"):
        rules_path = artifact("evaluation_yaml", episode["evaluation_yaml"])
        rules = load_document(rules_path)
        if rules.get("schema") == "atomic-task-evaluation/1":
            rules = dict(atomic_tasks=rules["atoms"])
        else:
            rules = rules.get("evaluation", rules)
        if not isinstance(rules.get("atomic_tasks", rules.get("semantic_tasks")), list):
            raise ValueError("evaluation_yaml must declare semantic_tasks, atomic_tasks or a compiled specification")
        if cfg.get("scoring", {}).get("decomposition") == "semantic_tasks" and "atomic_tasks" in rules:
            raise ValueError(
                "semantic_tasks mode cannot replace source tasks with atomic_tasks; use semantic_tasks bindings"
            )
        source_document["evaluation"] = rules
    from .source_actions import semantic_settings

    source_evaluation = semantic_settings(source_document)
    if cfg.get("scoring", {}).get("decomposition") == "semantic_tasks" and "atomic_tasks" in source_evaluation:
        raise ValueError("semantic_tasks mode compiles the source graph; use semantic_tasks for additional bindings")
    spec = compile_spec(
        source_document,
        sample_id=episode["id"],
        duration_s=episode["duration_s"],
        robot_manifests=robots,
        grasp_overrides=cfg.get("scoring", {}).get("grasp_overrides"),
        asset_root=episode.get("asset_root", cfg.get("asset_root")),
    )
    namespace = episode.get("atomic_namespace")
    if namespace:
        if not isinstance(namespace, str) or not namespace.strip():
            raise ValueError("atomic_namespace must be a nonempty string")
        for atom in spec["atoms"]:
            atom["id"] = namespace + ":" + atom["id"]
            atom["after"] = [namespace + ":" + dep for dep in atom.get("after", [])]
            atom["label"] = namespace + " · " + atom["label"]
        for node in spec.get("source_action_audit", {}).get("nodes", []):
            node["atomic_ids"] = [namespace + ":" + key for key in node["atomic_ids"]]
    spec["provenance"] = dict(
        artifacts=refs, configuration=cfg["config_path"], configuration_sha256=cfg["config_sha256"]
    )
    return dict(
        episode,
        **prepared,
        run_yaml=str(run),
        source_yaml=str(source),
        evaluation_yaml=str(rules_path) if episode.get("evaluation_yaml") else None,
        initial_snapshot=str(initial) if initial else None,
        specification=spec,
        provenance=refs,
    )
