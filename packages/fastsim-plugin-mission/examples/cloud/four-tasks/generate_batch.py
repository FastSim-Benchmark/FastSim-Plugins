"""Freeze OSS Run YAML inputs and write a single-entry Mission batch.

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
EXAMPLES_FROM_RPL = Path("repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/four-tasks")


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


def model_selection(task: str, repository: Path) -> tuple[dict, dict]:
    """All RPL-relative references are rooted in the selected installed checkout."""
    index_path = HERE / "models/index.json"
    index = json.loads(index_path.read_text())
    if index.get("schema") != "fastsim-four-task-model-examples/1" or task not in index["models"]:
        raise ValueError("Task has no model example in models/index.json")
    model = index["models"][task]
    relative = EXAMPLES_FROM_RPL / model["entry"]
    installed = repository / relative
    if not installed.is_file() or digest(installed.read_bytes()) != model["entry_sha256"]:
        raise ValueError("Installed RPL dependency does not contain this exact model example; sync the release lock")
    entry = yaml.safe_load(installed.read_bytes())
    if entry.get("schema") != "rpl-infer/1" or entry["policy"]["checkpoint"] != model["checkpoint_uri"]:
        raise ValueError("Model example checkpoint/schema differs from its published index")
    for reference in [entry.get("model_artifacts"), dict(
            uri=entry["defaults"]["inference_config"],
            sha256=entry["defaults"]["inference_config_sha256"])]:
        if reference is None or urlsplit(reference["uri"]).scheme:
            continue
        raw = Path(reference["uri"])
        if raw.is_absolute() or ".." in raw.parts:
            raise ValueError("Bundled model references must be safe RPL-relative paths")
        target = repository / raw
        if not target.is_file() or digest(target.read_bytes()) != reference["sha256"]:
            raise ValueError("Bundled model artifact SHA256 mismatch")
        if reference is entry.get("model_artifacts"):
            receipt = json.loads(target.read_text())
            if receipt.get("instruction") != model["instruction"]:
                raise ValueError("Model content receipt and published instruction conflict")
    selection = dict(uri=relative.as_posix(), sha256=model["entry_sha256"], instruction=model["instruction"])
    return model, selection


def fetch_source(client, row: dict, order: int, directory: Path) -> dict:
    bucket, key = s3_key(row["uri"])
    response = client.get_object(Bucket=bucket, Key=key, IfMatch=row["etag"])
    with response["Body"] as body:
        data = body.read()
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
                etag=response["ETag"], local=f"sources/{order:03d}.yaml", source_bytes_modified=False)


def generate(args, *, client=None) -> Path:
    bundle = args.bundle_directory.expanduser().resolve()
    if bundle.exists():
        raise ValueError("Bundle already exists; frozen selections are never overwritten. Choose a new directory")
    repository = args.repository_root.expanduser().resolve()
    model, selection = model_selection(args.task, repository)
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
    checkpoint = args.checkpoint_cache.expanduser().resolve()
    if not checkpoint.is_dir():
        raise ValueError("Checkpoint cache is unavailable; materialize original model files before generation")
    for field in ("model_python", "sdk_python", "urdf"):
        if not getattr(args, field).expanduser().is_file():
            raise ValueError(f"Worker {field} is unavailable")
    if not args.ik_config_directory.expanduser().is_dir():
        raise ValueError("Worker IK config directory is unavailable")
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
        if "etag" not in row:
            bucket, key = s3_key(row["uri"])
            head = client.head_object(Bucket=bucket, Key=key)
            row.update(bytes=head["ContentLength"], etag=head["ETag"],
                       last_modified=head["LastModified"].isoformat())
    bundle.mkdir(parents=True)
    (bundle / "sources").mkdir()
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
                     position_tolerance_m=.01, rotation_tolerance_rad=.08726646259971647,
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
                     model_examples_index_sha256=digest((HERE / "models/index.json").read_bytes()),
                     model_instruction_evidence=model["instruction_evidence"], source_yaml_modified=False,
                     model_action_source="real model predictions; no FSR replay", prior_results_imported=0))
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
    result.add_argument("--task", required=True, help="Model key from models/index.json")
    sources = result.add_mutually_exclusive_group(required=True)
    sources.add_argument("--source-list", type=Path, help="JSON/YAML sources list, or text URI [SHA256] per line")
    sources.add_argument("--source-prefix", help="Explicit OSS directory; no task has an implicit source prefix")
    result.add_argument("--count", type=int, help="Required for prefix; a full explicit list preserves its order")
    result.add_argument("--seed", type=int, default=20261023, help="Sampling seed; model seed stays in its RPL entry")
    result.add_argument("--repository-root", type=Path, required=True, help="Installed RPL checkout with synced repos/FastSim-Plugins")
    result.add_argument("--model-python", type=Path, required=True)
    result.add_argument("--sdk-python", type=Path, required=True)
    result.add_argument("--checkpoint-cache", type=Path, required=True, help="Original verified model files on this worker")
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
