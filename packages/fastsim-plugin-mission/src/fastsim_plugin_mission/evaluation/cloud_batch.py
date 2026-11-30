"""Freeze operator-selected OSS Run YAMLs and write a generic RPL Mission batch.

This deployment example does not start processes, load a model, prepare assets,
or interpret tasks. FastSim Core owns asset binding; Mission owns task parsing
and physical scoring. Requires PyYAML and boto3, with worker-owned credentials
from boto3's normal environment/profile/workload-role provider chain.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import random
import re
from urllib.parse import urlsplit

import yaml

HERE = Path(__file__).resolve().parent


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def interpreter_path(path: Path) -> str:
    # A venv interpreter is normally a symlink to the base Python. Following it
    # discards the venv and its installed model/SDK dependencies.
    return os.path.abspath(os.path.expanduser(os.fspath(path)))


def write_json(path: Path, value) -> None:
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")


def s3_key(uri: str) -> tuple[str, str]:
    parsed = urlsplit(uri)
    if (parsed.scheme != "s3" or not parsed.netloc or not parsed.path.lstrip("/")
            or parsed.query or parsed.fragment or parsed.username or parsed.password):
        raise ValueError("Source must be a plain s3://bucket/key URI")
    return parsed.netloc, parsed.path.lstrip("/")


def expected_digest(value) -> str | None:
    if value is not None and (not isinstance(value, str) or re.fullmatch(r"[0-9a-f]{64}", value) is None):
        raise ValueError("Expected SHA256 must be 64 lowercase hexadecimal characters")
    return value


def service_url(value: str) -> str:
    parsed = urlsplit(value)
    if (parsed.scheme not in {"http", "https"} or not parsed.hostname
            or parsed.username or parsed.password or parsed.query or parsed.fragment):
        raise ValueError("Data Service must be a credential-free HTTP(S) URL")
    return value.rstrip("/")


def make_client(args):
    import boto3
    from botocore.config import Config

    return boto3.Session(profile_name=args.oss_profile).client(
        "s3", endpoint_url=args.oss_endpoint, region_name=args.oss_region,
        config=Config(signature_version="s3v4", s3={"addressing_style": "path"},
                      proxies={}, retries={"max_attempts": 3}, max_pool_connections=8),
    )


def inventory(client, prefix: str) -> list[dict]:
    bucket, key = s3_key(prefix)
    if not key.endswith("/"):
        raise ValueError("--source-prefix must end with /; never pass a single YAML as a prefix")
    rows = []
    for page in client.get_paginator("list_objects_v2").paginate(Bucket=bucket, Prefix=key):
        for item in page.get("Contents", []):
            if item["Key"].endswith((".yaml", ".yml")):
                rows.append(dict(uri=f"s3://{bucket}/{item['Key']}", bytes=item["Size"],
                                 etag=item["ETag"], last_modified=item["LastModified"].isoformat()))
    return sorted(rows, key=lambda row: row["uri"])


def source_list(path: Path) -> list[dict]:
    text = path.read_text(encoding="utf-8")
    if path.suffix in {".json", ".yaml", ".yml"}:
        data = json.loads(text) if path.suffix == ".json" else yaml.safe_load(text)
        if isinstance(data, dict):
            data = data.get("sources", data.get("files"))
    else:
        data = [line.strip().split() for line in text.splitlines()
                if line.strip() and not line.lstrip().startswith("#")]
        data = [dict(uri=row[0], **({"sha256": row[1]} if len(row) == 2 else {}))
                if len(row) in {1, 2} else None for row in data]
    if not isinstance(data, list) or not data:
        raise ValueError("Source list must be a nonempty list of URIs or {uri, sha256} mappings")
    result = []
    for row in data:
        row = {"uri": row} if isinstance(row, str) else row
        if not isinstance(row, dict) or not isinstance(row.get("uri"), str):
            raise ValueError("Invalid source list item")
        s3_key(row["uri"])
        result.append(dict(uri=row["uri"], sha256=expected_digest(row.get("sha256"))))
    if len({row["uri"] for row in result}) != len(result):
        raise ValueError("Source list contains duplicate URIs")
    return result


def select(rows: list[dict], count: int, seed: int, task: str, *, explicit_list: bool) -> list[dict]:
    if not 0 < count <= len(rows):
        raise ValueError("Requested count must be positive and no larger than the source population")
    if explicit_list and count == len(rows):
        return [dict(row) for row in rows]
    task_seed = int(digest(f"{seed}:{task}".encode()), 16)
    return [dict(row) for row in random.Random(task_seed).sample(rows, count)]


def _prepared_selection(path: Path, args) -> tuple[dict, dict]:
    prepared = json.loads(path.read_text())
    if prepared.get("schema") != "fastsim-rpl-prepared-selection/1":
        raise ValueError("Expected fastsim-rpl-prepared-selection/1")
    selection = dict(prepared["rpl_inference"])
    args.checkpoint_cache = Path(prepared["checkpoint_directory"]["local"])
    receipt = prepared["preparation_receipt"]
    if digest(Path(receipt["uri"]).read_bytes()) != receipt["sha256"]:
        raise ValueError("Prepared model receipt SHA256 mismatch")
    metadata = dict(preparation_receipt=receipt)
    if "model_artifacts" in prepared:
        metadata["model_artifacts"] = prepared["model_artifacts"]
    return metadata, selection


def _discover_prepared_model(args, repository: Path, requested: dict) -> tuple[dict, dict]:
    """Resolve repository serving declarations by checkpoint content, never task names."""
    from .artifacts import sha256
    from .model_prepare import _repository_file, prepare_model

    weights = args.checkpoint_cache.expanduser().resolve() / "model.safetensors"
    if not weights.is_file():
        raise ValueError("Automatic serving discovery requires a cached model.safetensors")
    size, actual, matches = weights.stat().st_size, None, []
    for path in sorted((repository / "configs/checkpoints").glob("*/serving-inputs.json")):
        document = json.loads(path.read_text())
        if document.get("schema") != "rpl-serving-inputs/1":
            continue
        models = [row for row in document.get("files", []) if row.get("path") == "model.safetensors"]
        if len(models) != 1 or models[0].get("size") != size:
            continue
        if actual is None:
            actual = sha256(weights)
        if models[0].get("sha256") == actual:
            matches.append((path, document))
    if len(matches) != 1:
        raise ValueError("Cached weights must match exactly one published RPL serving declaration; "
                         f"found {len(matches)}")
    path, document = matches[0]
    if args.export_manifest_sha256:
        expected_digest(args.export_manifest_sha256)
        provenance = document.get("provenance", {})
        published = {provenance.get("metadata_export", {}).get("sha256"),
                     provenance.get("official_metadata_manifest_sha256")}
        if args.export_manifest_sha256 not in published:
            raise ValueError("Expected export manifest SHA256 differs from matched RPL provenance")
    candidate = yaml.safe_load(_repository_file(repository, document["entry"]).read_text())
    if requested.get("execution") != candidate.get("execution"):
        raise ValueError("Requested RPL execution differs from the matched serving declaration")
    execution = candidate.get("execution", {})
    for layer in [requested.get("defaults", {}), *requested.get("cases", [])]:
        if any(key in layer and layer[key] != value for key, value in execution.items()):
            raise ValueError("Requested RPL case/default execution differs from the matched serving declaration")
    requested_defaults, candidate_defaults = requested.get("defaults", {}), candidate.get("defaults", {})
    for key in ("normalization_dataset_repo_id", "inference_config_sha256"):
        if key in requested_defaults and requested_defaults[key] != candidate_defaults.get(key):
            raise ValueError("Requested RPL model semantics differ from the matched serving declaration")
    case_name = args.case
    cases = candidate.get("cases", [])
    if case_name and not any(row.get("name") == case_name for row in cases):
        selected = [row for row in requested.get("cases", []) if row.get("name") == case_name]
        if (len(selected) != 1 or len(cases) != 1 or selected[0].get("seed") is None
                or selected[0].get("seed") != cases[0].get("seed")):
            raise ValueError("Requested --case is unavailable in the matched serving declaration")
        case_name = cases[0]["name"]
    checkpoint_uri = args.checkpoint_uri or requested.get("policy", {}).get("checkpoint")
    if not checkpoint_uri:
        raise ValueError("Automatic serving discovery requires --checkpoint-uri or an RPL policy checkpoint")
    output = args.bundle_directory.expanduser().resolve() / "model-prepared"
    prepare_model(repository_root=repository, model_inputs=str(path.relative_to(repository)),
                  checkpoint_uri=checkpoint_uri, checkpoint_cache=args.checkpoint_cache,
                  output_directory=output, case_name=case_name, offline=True)
    metadata, selection = _prepared_selection(output / "selection.json", args)
    metadata["serving_discovery"] = dict(repository_path=str(path.relative_to(repository)),
        sha256=sha256(path), requested_entry_sha256=digest((repository / args.rpl_entry).read_bytes()),
        requested_case=args.case, selected_case=case_name)
    if args.instruction:
        selection["instruction"] = args.instruction
    return metadata, selection


def model_selection(args, repository: Path) -> tuple[dict, dict]:
    """Consume a published RPL entry or a worker-generated prepared selection."""
    if args.prepared_model:
        if args.export_manifest_sha256 or args.case:
            raise ValueError("Prepared selections already own their raw/export provenance and case")
        return _prepared_selection(args.prepared_model, args)
    if args.checkpoint_cache is None:
        raise ValueError("--rpl-entry requires --checkpoint-cache")
    entry = (repository / args.rpl_entry).resolve()
    if not entry.is_relative_to(repository) or not entry.is_file():
        raise ValueError("--rpl-entry must be a file in the selected RPL checkout")
    doc = yaml.safe_load(entry.read_bytes())
    if doc.get("schema") != "rpl-infer/1":
        raise ValueError("Expected a published rpl-infer/1 entry")
    if (not args.export_manifest_sha256
            or not (args.checkpoint_cache.expanduser() / "export-manifest.json").is_file()):
        return _discover_prepared_model(args, repository, doc)
    expected_digest(args.export_manifest_sha256)
    metadata = dict(export_manifest_sha256=args.export_manifest_sha256,
                    original_entry_sha256=digest(entry.read_bytes()))
    if args.case:
        chosen = [row for row in doc.get("cases", []) if row.get("name") == args.case]
        if len(chosen) != 1:
            raise ValueError("--case must select exactly one named case from the published RPL entry")
        doc["cases"] = chosen
        metadata["selected_case"] = args.case
        metadata["entry_projection"] = doc
    selection = dict(uri=str(entry), sha256=digest(entry.read_bytes()))
    if args.instruction:
        selection["instruction"] = args.instruction
    if args.checkpoint_uri:
        selection["checkpoint_uri"] = args.checkpoint_uri
    return metadata, selection


def fetch_source(client, row: dict, order: int, directory: Path) -> dict:
    if "cache_file" in row:
        data = Path(row["cache_file"]).read_bytes()
        metadata = dict(transport="verified-source-cache")
    else:
        bucket, key = s3_key(row["uri"])
        response = client.get_object(Bucket=bucket, Key=key, IfMatch=row["etag"])
        with response["Body"] as body:
            data = body.read()
        metadata = dict(etag=response["ETag"])
    actual = digest(data)
    if len(data) != row["bytes"] or row.get("sha256") not in {None, actual}:
        raise ValueError("Selected source YAML size or SHA256 mismatch")
    try:
        document = yaml.safe_load(data)
    except yaml.YAMLError as error:
        raise ValueError("Selected source is not a valid Run YAML") from error
    if not isinstance(document, dict) or document.get("schema") != "fastsim/2":
        raise ValueError("Selected source must be a production fastsim/2 Run YAML, not an RPL entry or FSR")
    destination = directory / f"{order:03d}.yaml"
    with destination.open("xb") as stream:
        stream.write(data)
    return dict(draw_order=order, uri=row["uri"], sha256=actual, bytes=len(data),
                local=f"sources/{order:03d}.yaml", source_bytes_modified=False, **metadata)


def generate(args, *, client=None) -> Path:
    args.oss_endpoint = service_url(args.oss_endpoint)
    bundle = args.bundle_directory.expanduser().resolve()
    if bundle.exists():
        raise ValueError("Bundle already exists; frozen selections are never overwritten. Choose a new directory")
    repository = args.repository_root.expanduser().resolve()
    if args.data_service:
        if not args.asset_library.strip() or args.asset_library.startswith(("/", "s3:", "file:")):
            raise ValueError("--asset-library must be a cloud Data Service library ID in service mode")
        binding = dict(data_service=service_url(args.data_service), asset_library=args.asset_library)
    else:
        project = args.project.expanduser().resolve()
        if not project.is_file():
            raise ValueError("Worker FastSim project is unavailable")
        document = yaml.safe_load(project.read_bytes())
        if not isinstance(document, dict) or document.get("schema") != "fastsim-project/1":
            raise ValueError("Worker project must use the native fastsim-project/1 schema")
        if "://" in args.asset_library:
            raise ValueError("Project mode requires an existing worker OSS mount/cache directory")
        library = Path(args.asset_library).expanduser().resolve()
        if not library.is_dir():
            raise ValueError("Worker OSS asset mount/cache root is unavailable")
        binding = dict(project=str(project), asset_library=str(library))
    output = args.output_directory.expanduser().resolve()
    results = (args.results_root or output.parent).expanduser().resolve()
    if output == results or not output.is_relative_to(results):
        raise ValueError("Output directory must be beneath results-root")
    if output.exists():
        raise ValueError("Evaluation output already exists; choose a new output directory")
    if not 0 < args.max_sim_seconds <= 300:
        raise ValueError("Simulation budget must be in (0, 300] seconds")
    if len({args.native_port, args.sdk_port, args.dashboard_port}) != 3:
        raise ValueError("Native, SDK and dashboard ports must differ")
    if any(not 1 <= p <= 65535 for p in (args.native_port, args.sdk_port, args.dashboard_port)):
        raise ValueError("Ports must be in 1..65535")
    if args.checkpoint_cache is None:
        raise ValueError("A worker checkpoint cache is required")
    checkpoint = args.checkpoint_cache.expanduser().resolve()
    if not checkpoint.is_dir():
        raise ValueError("Checkpoint cache is unavailable; materialize original model files before generation")
    for field in ("model_python", "sdk_python", "urdf"):
        if not getattr(args, field).expanduser().is_file():
            raise ValueError(f"Worker {field} is unavailable")
    if not args.ik_config_directory.expanduser().is_dir():
        raise ValueError("Worker IK config directory is unavailable")
    cache = args.source_cache
    if cache and not args.source_list:
        raise ValueError("--source-cache requires an explicit SHA256-pinned source list")
    if cache is None:
        client = client or make_client(args)
    if args.source_prefix:
        if args.count is None:
            raise ValueError("--source-prefix requires an explicit --count")
        population = inventory(client, args.source_prefix)
    else:
        population = source_list(args.source_list)
    count = args.count if args.count is not None else len(population)
    selected = select(population, count, args.seed, args.task, explicit_list=args.source_list is not None)
    # Resolve identity metadata, then freeze before GET or parsing selected YAML.
    for row in selected:
        if cache is not None:
            if not row.get("sha256"):
                raise ValueError("Every cached source must declare its production SHA256")
            candidate = cache / row["sha256"]
            row.update(cache_file=str(candidate.resolve()), bytes=candidate.stat().st_size)
        elif "etag" not in row:
            bucket, key = s3_key(row["uri"])
            head = client.head_object(Bucket=bucket, Key=key)
            row.update(bytes=head["ContentLength"], etag=head["ETag"],
                       last_modified=head["LastModified"].isoformat())
    bundle.mkdir(parents=True, exist_ok=False)
    model, selection = model_selection(args, repository)
    (bundle / "sources").mkdir()
    if "entry_projection" in model:
        entry = bundle / "model.rpl.yaml"
        entry.write_text(yaml.safe_dump(model.pop("entry_projection"), sort_keys=False, allow_unicode=True))
        selection.update(uri=str(entry), sha256=digest(entry.read_bytes()))
    inventory_sha = digest(json.dumps(population, ensure_ascii=False, sort_keys=True).encode())
    frozen = dict(schema="fastsim-model-evaluation-source-selection/1", task_family=args.task,
                  selected_at_utc=datetime.now(timezone.utc).isoformat(), seed=args.seed,
                  task_seed_sha256=digest(f"{args.seed}:{args.task}".encode()),
                  population_count=len(population), population_sha256=inventory_sha,
                  count=count, selected=selected, selection_frozen_before_get=True,
                  source_selection_uses_scores_or_parse_results=False,
                  algorithm="explicit full list order or random.Random(SHA256(seed:task)).sample without replacement")
    write_json(bundle / "selection.json", frozen)
    with ThreadPoolExecutor(max_workers=4) as pool:
        files = list(pool.map(lambda item: fetch_source(client, item[1], item[0], bundle / "sources"),
                              enumerate(selected, 1)))
    source_manifest = dict(schema="fastsim-model-evaluation-source-manifest/1", task_family=args.task,
                           selection_sha256=digest((bundle / "selection.json").read_bytes()),
                           files=files, count=len(files), input_fsr_required=False)
    write_json(bundle / "sources.json", source_manifest)
    cache = dict(local=str(checkpoint))
    if model.get("export_manifest_sha256"):
        cache["export_manifest_sha256"] = model["export_manifest_sha256"]
    oss = dict(endpoint_url=args.oss_endpoint, region_name=args.oss_region)
    if args.oss_profile:
        oss["profile"] = args.oss_profile
    batch = dict(schema="fastsim-evaluation-batch/1", evaluation_mode="model_inference",
                 task_family=args.task, output_directory=str(output), results_root=str(results),
                 **binding, rpl_inference=selection,
                 rpl_runtime=dict(repository_root=str(repository), checkpoint_directory=cache,
                     model_python=interpreter_path(args.model_python),
                     sdk_python=interpreter_path(args.sdk_python),
                     urdf=str(args.urdf.expanduser().resolve()),
                     ik_config_directory=str(args.ik_config_directory.expanduser().resolve()),
                     binding_profile="g2-official@1", ports=dict(native=args.native_port, sdk=args.sdk_port)),
                 oss=oss, scoring=dict(decomposition="semantic_tasks", grasp_overrides=dict(
                     position_tolerance_m=.05, rotation_tolerance_rad=.5235987755982988,
                     stability_duration_s=.75)),
                 capture_hz=10, video_fps=10, export_video=True, wall_timeout_s=7200,
                 dashboard=dict(enabled=True, port=args.dashboard_port, export_image=True,
                                browser_sandbox=not args.browser_no_sandbox),
                 record_plugin=dict(use="plugin://fastsim/record", config=dict(appearance="off", integrity="structural",
                     output=dict(name="auto"), streams=dict(lifecycle=True, events=True, control=True,
                     observations=dict(mode="none", include={}), render_state=dict(enabled=True, rate_hz=30), cameras={}))),
                 display=dict(title=f"{args.task} · unified RPL model evaluation", subtitle="Original production YAML; live model inference; physical Mission scoring"),
                 episodes=[dict(id=f"{args.task}-{i:03d}-{digest(row['uri'].encode())[:10]}",
                     task_family=args.task, duration_s=args.max_sim_seconds,
                     source_yaml={key: row[key] for key in ("uri", "local", "sha256")})
                     for i, row in enumerate(files, 1)],
                 software_versions=dict(source_manifest_sha256=digest((bundle / "sources.json").read_bytes()),
                     model_entry_sha256=selection["sha256"],
                     model_preparation=model, source_yaml_modified=False,
                     model_action_source="real model predictions; no FSR replay", prior_results_imported=0))
    if args.source_resource_base:
        root = args.source_resource_base.expanduser().resolve()
        if not root.is_dir():
            raise ValueError("Source resource base must be an existing cloud worker source-library root")
        batch["source_resource_base"] = str(root)
    if args.evaluation_yaml:
        rules = args.evaluation_yaml.expanduser().resolve()
        data = rules.read_bytes()
        (bundle / "evaluation.yaml").write_bytes(data)
        for episode in batch["episodes"]:
            episode["evaluation_yaml"] = dict(uri="evaluation.yaml", sha256=digest(data))
    if args.runtime_settings:
        settings = yaml.safe_load(args.runtime_settings.read_text())
        allowed = {"scoring", "environment_plugins", "rpl_runtime", "source_plugin_excludes"}
        if not isinstance(settings, dict) or set(settings) - allowed:
            raise ValueError("Runtime settings only accept scoring, environment_plugins, rpl_runtime, source_plugin_excludes")
        if "scoring" in settings:
            batch["scoring"].update(settings["scoring"])
        if "environment_plugins" in settings:
            batch["environment_plugins"] = settings["environment_plugins"]
        if "source_plugin_excludes" in settings:
            batch["source_plugin_excludes"] = settings["source_plugin_excludes"]
        env = settings.get("rpl_runtime", {})
        if set(env) - {"environment", "model_environment", "sdk_environment", "joint_target_bindings", "camera_mount_bindings"}:
            raise ValueError("Runtime settings RPL fields only accept process environment bindings")
        for key, mapping in env.items():
            if key in {"joint_target_bindings", "camera_mount_bindings"}:
                continue
            if not isinstance(mapping, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in mapping.items()):
                raise ValueError("Worker environment bindings must be string mappings")
            if any(re.search(r"(^|_)(SECRET|PASSWORD|TOKEN|CREDENTIALS?|ACCESS_KEY|PRIVATE_KEY|API_KEY|AUTHORIZATION|PASSWD)(_|$)", key, re.I)
                   for key in mapping):
                raise ValueError("Keep credentials in the worker provider chain, not saved runtime settings")
        batch["rpl_runtime"].update(env)
    path = bundle / "batch.yaml"
    with path.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(batch, stream, sort_keys=False, allow_unicode=True)
    write_json(bundle / "preparation.json", dict(schema="fastsim-model-evaluation-batch-preparation/1", status="prepared",
        task=args.task, count=len(files), batch_sha256=digest(path.read_bytes()),
        selection_sha256=digest((bundle / "selection.json").read_bytes()),
        model_entry_sha256=selection["sha256"], asset_preparation_performed=False,
        task_interpretation_performed=False, model_or_simulator_started=False, secret_values_persisted=False))
    return path


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--task", required=True, help="Task family used to label this batch; does not select a model")
    models = result.add_mutually_exclusive_group(required=True)
    models.add_argument("--prepared-model", type=Path, help="Worker model_prepare selection.json")
    models.add_argument("--rpl-entry", type=Path, help="Published RPL entry, relative to repository-root")
    result.add_argument("--export-manifest-sha256", help="Publisher SHA256 of complete export-manifest.json")
    result.add_argument("--case", help="Select one named case from a published multi-case RPL entry")
    result.add_argument("--checkpoint-uri", help="Operator-selected checkpoint locator for a published RPL entry")
    result.add_argument("--instruction", help="Explicit instruction when the RPL entry has no unambiguous prompt")
    result.add_argument("--source-resource-base", type=Path, help="Cloud logical root for relative semantic/FK resources in the original Run YAML")
    result.add_argument("--evaluation-yaml", type=Path, help="Optional source semantic bindings; augments source tasks")
    result.add_argument("--runtime-settings", type=Path, help="Optional worker-scoped environment/scoring settings")
    sources = result.add_mutually_exclusive_group(required=True)
    sources.add_argument("--source-list", type=Path, help="JSON/YAML sources list, or text URI [SHA256] per line")
    sources.add_argument("--source-prefix", help="Explicit OSS directory; no task has an implicit source prefix")
    result.add_argument("--source-cache", type=Path, help="Worker cache of original test YAML bytes named by production SHA256")
    result.add_argument("--count", type=int, help="Required for prefix; a full explicit list preserves its order")
    result.add_argument("--seed", type=int, default=20261023, help="Sampling seed; model seed stays in its RPL entry")
    result.add_argument("--repository-root", type=Path, required=True, help="Installed RPL checkout with synced repos/FastSim-Plugins")
    result.add_argument("--model-python", type=Path, required=True)
    result.add_argument("--sdk-python", type=Path, required=True)
    result.add_argument("--checkpoint-cache", type=Path, help="Original verified model files on this worker")
    result.add_argument("--urdf", type=Path, required=True, help="Worker copy of declared official inference URDF")
    result.add_argument("--ik-config-directory", type=Path, required=True)
    binding = result.add_mutually_exclusive_group(required=True)
    binding.add_argument("--data-service", help="Optional cloud FastSim Data Service URL supplied by operator")
    binding.add_argument("--project", type=Path, help="Native FastSim project for this worker's existing OSS asset mount/cache")
    result.add_argument("--asset-library", required=True, help="Service mode: registered library ID; project mode: existing worker OSS mount/cache root")
    result.add_argument("--bundle-directory", type=Path, required=True, help="New directory for frozen source inputs and batch.yaml")
    result.add_argument("--output-directory", type=Path, required=True, help="New evaluation result directory")
    result.add_argument("--results-root", type=Path)
    result.add_argument("--max-sim-seconds", type=float, default=300)
    result.add_argument("--native-port", type=int, default=50375)
    result.add_argument("--sdk-port", type=int, default=9075)
    result.add_argument("--dashboard-port", type=int, default=8805)
    result.add_argument("--browser-no-sandbox", action="store_true", help="Only for deployment containers requiring it")
    result.add_argument("--oss-endpoint", default="https://s3-internal.cn-north-1.jdcloud-oss.com")
    result.add_argument("--oss-region", default="cn-north-1")
    result.add_argument("--oss-profile", help="Optional AWS profile name; otherwise normal worker provider chain")
    return result


def main() -> None:
    args = parser().parse_args()
    try:
        path = generate(args)
    except Exception as error:
        # boto3/HTTP exceptions can contain transport details. Do not print
        # provider internals; explicit validation errors contain no credentials.
        message = str(error) if isinstance(error, ValueError) else type(error).__name__
        raise SystemExit("Batch preparation failed: " + message) from None
    print(path)


if __name__ == "__main__":
    main()
