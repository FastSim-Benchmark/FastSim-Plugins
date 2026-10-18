"""Durable evaluation result interface, including post-Record final settlement."""
from __future__ import annotations

import fcntl
import hashlib
import json
import time
from pathlib import Path
from urllib.parse import urlsplit

from .artifacts import read_json, sha256, write_json

INDEX_SCHEMA = "fastsim-evaluation-results/1"
RESULT_SCHEMA = "fastsim-evaluation-result/1"


def receive_result(output, report):
    """Persist the final result after Runtime seals Record; never mutate the FSR."""
    output = Path(output)
    value = dict(schema=RESULT_SCHEMA, run_id=report.get("run_id"), sample_id=report["sample_id"],
                 final=True, result=report)
    path = output / "evaluation-result.json"
    previous = read_json(path)
    if previous is not None and previous != value:
        raise ValueError("An immutable final result already exists for this run")
    write_json(path, value)
    return value


def register_batch(output, manifest, summary):
    output = Path(output).resolve()
    root = Path(manifest.get("results_root", output.parent)).resolve()
    if not output.is_relative_to(root) or output == root:
        raise ValueError("Batch output must be a directory under results_root")
    root.mkdir(parents=True, exist_ok=True)
    identity = manifest.get("batch_id") or hashlib.sha256(str(output).encode()).hexdigest()[:24]
    with (root / ".result-index.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        index = read_json(root / "result-index.json", dict(schema=INDEX_SCHEMA, batches={}))
        if index.get("schema") != INDEX_SCHEMA:
            raise ValueError("Unsupported result index schema")
        previous = index["batches"].get(identity)
        relative = str(output.relative_to(root))
        if previous and previous["directory"] != relative:
            raise ValueError("Batch id already belongs to a different directory")
        runner = read_json(output / "runner-status.json", {})
        index["batches"][identity] = dict(
            id=identity, directory=relative, task_family=manifest.get("task_family"),
            title=manifest.get("display", {}).get("title", output.name),
            evaluation_mode=manifest.get("evaluation_mode", "model_inference"),
            status=runner.get("status", "preparing"), updated_wall_s=time.time(),
            planned_count=summary.get("planned_count", 0), completed_count=summary.get("completed_count", 0),
            mean_score=summary.get("mean_score"), success_rate=summary.get("success_rate"),
            success_count=summary.get("success_count", 0), failure_count=summary.get("failure_count", 0),
            invalid_count=summary.get("invalid_count", 0),
        )
        write_json(root / "result-index.json", index)
    write_json(output / "result-location.json", dict(schema=INDEX_SCHEMA, batch_id=identity, directory=relative))
    return index["batches"][identity]


def artifact_manifest(output):
    output = Path(output).resolve()
    files = []
    for path in sorted(output.rglob("*")):
        if not path.is_file() or not path.resolve().is_relative_to(output):
            continue
        if path.name == "artifact-manifest.json" or path.suffix in {".lock", ".tmp", ".part"}:
            continue
        files.append(dict(path=str(path.relative_to(output)), bytes=path.stat().st_size, sha256=sha256(path)))
    value = dict(schema="fastsim-evaluation-artifacts/1", files=files, total_bytes=sum(x["bytes"] for x in files))
    write_json(output / "artifact-manifest.json", value)
    return value


def upload(output, destination, *, endpoint=None):
    """Explicit caller-selected output prefix; manifest is the last uploaded object."""
    import boto3
    from botocore.config import Config

    output = Path(output).resolve()
    target = urlsplit(destination)
    if target.scheme != "s3" or not target.netloc or not target.path.strip("/"):
        raise ValueError("A dedicated s3://bucket/results-prefix/ destination is required")
    runner = read_json(output / "runner-status.json", {})
    if runner.get("status") != "complete":
        raise ValueError("Only a completed batch may be published")
    value = artifact_manifest(output)
    client = boto3.client("s3", endpoint_url=endpoint,
                          config=Config(s3={"addressing_style": "path"}, retries={"max_attempts": 6}))
    prefix = target.path.strip("/") + "/"
    objects = []
    for item in value["files"]:
        key = prefix + item["path"]
        client.upload_file(str(output / item["path"]), target.netloc, key,
                           ExtraArgs={"Metadata": {"sha256": item["sha256"]}})
        head = client.head_object(Bucket=target.netloc, Key=key)
        if head["ContentLength"] != item["bytes"] or head.get("Metadata", {}).get("sha256") != item["sha256"]:
            raise ValueError("Uploaded object verification failed: " + item["path"])
        objects.append(dict(path=item["path"], uri="s3://" + target.netloc + "/" + key, **{k:item[k] for k in ("bytes", "sha256")}))
    client.upload_file(str(output / "artifact-manifest.json"), target.netloc, prefix + "artifact-manifest.json")
    receipt = dict(schema="fastsim-evaluation-upload/1", destination=destination, files=objects,
                   manifest_uri="s3://" + target.netloc + "/" + prefix + "artifact-manifest.json")
    write_json(output / "upload-receipt.json", receipt)
    return receipt
