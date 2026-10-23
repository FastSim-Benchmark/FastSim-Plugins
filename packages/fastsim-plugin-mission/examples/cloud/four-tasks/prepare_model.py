"""Download and verify one fixed example model, without starting inference or simulation.

Only original files declared by a SHA-pinned official export manifest or the
bundled deployment content receipt are fetched. Worker credentials come from
boto3's standard provider chain. No asset preparation or latest-step discovery.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import sys
from urllib.parse import urlsplit
import uuid

import yaml

HERE = Path(__file__).resolve().parent
EXAMPLES_FROM_RPL = PurePosixPath("repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/four-tasks")
CHUNK_BYTES = 8 * 1024 * 1024
MAX_MANIFEST_BYTES = 16 * 1024 * 1024


class ValidationError(ValueError):
    """Validation text is safe to display; transport exceptions are never echoed."""


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256(value) -> str:
    if not isinstance(value, str) or re.fullmatch(r"[0-9a-f]{64}", value) is None:
        raise ValidationError("Invalid SHA256 in model declaration")
    return value


def safe_path(value) -> str:
    if (not isinstance(value, str) or not value or "\\" in value or ":" in value
            or any(ord(c) < 32 for c in value)
            or any(p in {"", ".", ".."} for p in value.split("/"))
            or PurePosixPath(value).is_absolute()):
        raise ValidationError("Manifest file path must be a safe relative POSIX path")
    return value


def s3_location(uri: str) -> tuple[str, str]:
    parsed = urlsplit(uri)
    if (parsed.scheme != "s3" or not parsed.netloc or not parsed.path.endswith("/")
            or parsed.query or parsed.fragment or parsed.username or parsed.password):
        raise ValidationError("Model checkpoint must be a plain fixed s3:// directory URI")
    return parsed.netloc, parsed.path.lstrip("/")


def endpoint_url(value: str) -> str:
    parsed = urlsplit(value)
    if (parsed.scheme not in {"http", "https"} or not parsed.hostname
            or parsed.username or parsed.password or parsed.query or parsed.fragment):
        raise ValidationError("OSS endpoint must be a credential-free HTTP(S) URL")
    return value.rstrip("/")


def make_client(args):
    import boto3
    from botocore.config import Config

    return boto3.Session(profile_name=args.oss_profile).client(
        "s3", endpoint_url=endpoint_url(args.oss_endpoint), region_name=args.oss_region,
        config=Config(signature_version="s3v4", s3={"addressing_style": "path"},
                      proxies={}, retries={"max_attempts": 3}),
    )


def hash_file(path: Path) -> tuple[str, int]:
    result, size = hashlib.sha256(), 0
    with path.open("rb") as stream:
        while block := stream.read(CHUNK_BYTES):
            result.update(block)
            size += len(block)
    return result.hexdigest(), size


def target_path(cache: Path, relative: str) -> Path:
    path = cache
    for part in safe_path(relative).split("/"):
        path = path / part
        if path.is_symlink():
            raise ValidationError("Model cache must not contain symlink file paths")
    return path


def ensure_file(client, bucket: str, prefix: str, cache: Path, spec: dict,
                *, verify_only: bool, manifest: bool = False) -> dict:
    """Validate cached bytes; otherwise stream/resume a part and atomically publish."""
    relative, expected = safe_path(spec["path"]), sha256(spec["sha256"])
    expected_size = spec.get("size")
    destination = target_path(cache, relative)
    if destination.is_file():
        actual, size = hash_file(destination)
        if actual == expected and (expected_size is None or size == expected_size):
            return dict(path=relative, sha256=actual, bytes=size, status="verified_cache")
    if verify_only:
        raise ValidationError("Missing or invalid cached model file: " + relative)
    destination.parent.mkdir(parents=True, exist_ok=True)
    partial = target_path(cache, str(PurePosixPath(relative).with_name("." + destination.name + ".download.part")))
    if partial.exists() and not partial.is_file():
        raise ValidationError("Partial download is not a regular file")
    offset = partial.stat().st_size if partial.exists() else 0
    # Manifest identity is pinned before trusting its file list. Never resume it.
    if manifest or expected_size is None or offset >= expected_size:
        offset = 0
    running = hashlib.sha256()
    if offset:
        with partial.open("rb") as stream:
            while block := stream.read(CHUNK_BYTES):
                running.update(block)
    response = client.get_object(Bucket=bucket, Key=prefix + relative,
                                 **({"Range": f"bytes={offset}-"} if offset else {}))
    with response["Body"] as body:
        length = response.get("ContentLength")
        if not isinstance(length, int) or length < 0:
            raise ValidationError("Model download has no valid ContentLength")
        full_size = expected_size if expected_size is not None else length
        if manifest and full_size > MAX_MANIFEST_BYTES:
            raise ValidationError("Official export manifest exceeds size limit")
        if length != full_size - offset:
            raise ValidationError("Model response size differs from declared file size")
        if offset and response.get("ContentRange") != f"bytes {offset}-{full_size - 1}/{full_size}":
            raise ValidationError("Partial model response does not match requested byte range")
        size = offset
        with partial.open("ab" if offset else "wb") as stream:
            while block := body.read(CHUNK_BYTES):
                size += len(block)
                if size > full_size:
                    raise ValidationError("Model response exceeds declared file size")
                running.update(block)
                stream.write(block)
            stream.flush()
            os.fsync(stream.fileno())
    if size != full_size or running.hexdigest() != expected:
        partial.unlink(missing_ok=True)
        raise ValidationError("Downloaded model size or SHA256 mismatch: " + relative)
    os.replace(partial, destination)
    return dict(path=relative, sha256=expected, bytes=size, status="downloaded",
                resumed_bytes=offset)


def file_specs(document: dict) -> list[dict]:
    rows = document.get("files")
    if not isinstance(rows, list) or not rows:
        raise ValidationError("Model declaration has no file list")
    result = {}
    for row in rows:
        if not isinstance(row, dict):
            raise ValidationError("Invalid model file declaration")
        path = safe_path(row.get("path"))
        if (path == "export-manifest.json" or path.endswith(".download.part") or any(
                token in part.lower() for part in PurePosixPath(path).parts
                for token in ("optimizer", "rng_state", "random_state", "scheduler"))):
            raise ValidationError("Manifest includes its own identity or training recovery payload")
        size = row.get("size")
        if not isinstance(size, int) or isinstance(size, bool) or size < 0:
            raise ValidationError("Invalid declared model file size")
        spec = dict(path=path, sha256=sha256(row.get("sha256")), size=size)
        if path in result:
            raise ValidationError("Duplicate file declarations are not permitted")
        result[path] = spec
    return list(result.values())


def load_model(task: str) -> tuple[dict, dict, dict | None]:
    index = json.loads((HERE / "models/index.json").read_bytes())
    if index.get("schema") != "fastsim-four-task-model-examples/1" or task not in index["models"]:
        raise ValidationError("Unknown fixed example model")
    model = index["models"][task]
    entry_bytes = (HERE / safe_path(model["entry"])).read_bytes()
    if digest(entry_bytes) != sha256(model["entry_sha256"]):
        raise ValidationError("Bundled RPL entry SHA256 mismatch")
    entry = yaml.safe_load(entry_bytes)
    if entry.get("schema") != "rpl-infer/1" or entry["policy"]["checkpoint"] != model["checkpoint_uri"]:
        raise ValidationError("Bundled entry checkpoint differs from fixed model index")
    s3_location(model["checkpoint_uri"])
    reference = entry.get("model_artifacts")
    receipt = None
    if model.get("checkpoint_authority") == "deployment_content_receipt":
        if not isinstance(reference, dict):
            raise ValidationError("Raw model requires a pinned content receipt")
        path = PurePosixPath(safe_path(reference.get("uri")))
        if not path.is_relative_to(EXAMPLES_FROM_RPL):
            raise ValidationError("Content receipt must reference this bundled example directory")
        raw = (HERE / path.relative_to(EXAMPLES_FROM_RPL)).read_bytes()
        if digest(raw) != sha256(reference.get("sha256")):
            raise ValidationError("Bundled content receipt SHA256 mismatch")
        receipt = json.loads(raw)
        if (receipt.get("schema") != "fastsim-rpl-model-content/1"
                or receipt.get("authority") != "deployment_content_receipt"
                or receipt.get("checkpoint_uri") != model["checkpoint_uri"]
                or receipt.get("instruction") != model["instruction"]):
            raise ValidationError("Raw content receipt disagrees with model identity")
    elif model.get("checkpoint_authority") != "official_export_manifest":
        raise ValidationError("Model has no supported pinned content authority")
    return model, entry, receipt


def prepare(args, *, client=None) -> dict:
    model, entry, content = load_model(args.task)
    cache = args.checkpoint_cache.expanduser().absolute()
    if cache.is_symlink():
        raise ValidationError("Checkpoint cache must not itself be a symlink")
    cache = cache.resolve()
    receipt_path = args.receipt.expanduser().resolve()
    if receipt_path == cache or receipt_path.is_relative_to(cache):
        raise ValidationError("Preparation receipt must be outside the original checkpoint cache")
    if not cache.is_dir():
        if args.verify_only:
            raise ValidationError("Checkpoint cache does not exist")
        cache.mkdir(parents=True)
    bucket, prefix = s3_location(model["checkpoint_uri"])
    if not args.verify_only:
        client = client or make_client(args)
    verified = []
    if content is None:
        manifest = dict(path="export-manifest.json", sha256=sha256(model.get("export_manifest_sha256")))
        verified.append(ensure_file(client, bucket, prefix, cache, manifest,
                                    verify_only=args.verify_only, manifest=True))
        declaration = json.loads((cache / "export-manifest.json").read_bytes())
        specs = file_specs(declaration)
        inference = [row for row in specs if row["path"] == "inference.yaml"]
        if (declaration.get("model") != "pi05" or len(inference) != 1
                or inference[0]["sha256"] != sha256(model.get("inference_sha256"))):
            raise ValidationError("Official model/inference declaration disagrees with fixed index")
    else:
        specs = file_specs(content)
        if {r["path"] for r in specs} != {"model.safetensors", "train_config.json", "training_step.json"}:
            raise ValidationError("Raw cosmetics receipt must contain only its three original model files")
    # Validate every path and symlink before any declared payload is requested.
    for spec in specs:
        target_path(cache, spec["path"])
    for spec in specs:
        verified.append(ensure_file(client, bucket, prefix, cache, spec, verify_only=args.verify_only))
    report = dict(schema="fastsim-example-model-preparation/1", status="ok", task=args.task,
                  prepared_at_utc=datetime.now(timezone.utc).isoformat(),
                  checkpoint_uri=model["checkpoint_uri"], checkpoint_cache=str(cache),
                  checkpoint_authority=model["checkpoint_authority"], entry_sha256=model["entry_sha256"],
                  instruction=model["instruction"], instruction_evidence=model["instruction_evidence"],
                  verify_only=args.verify_only, files=verified, file_count=len(verified),
                  export_manifest_created=False,
                  official_export_manifest_downloaded=any(
                      r["path"] == "export-manifest.json" and r["status"] == "downloaded" for r in verified),
                  optimizer_or_resume_training_payload_downloaded=False,
                  simulation_assets_prepared=False, inference_or_simulation_started=False,
                  network_requests_permitted=not args.verify_only)
    if content is not None:
        report["content_receipt_sha256"] = entry["model_artifacts"]["sha256"]
        report["official_export_manifest_published"] = False
    else:
        report["export_manifest_sha256"] = model["export_manifest_sha256"]
    receipt_path.parent.mkdir(parents=True, exist_ok=True)
    temporary = receipt_path.with_name("." + receipt_path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        os.replace(temporary, receipt_path)
    finally:
        temporary.unlink(missing_ok=True)
    return report


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--task", required=True, help="Fixed model key from models/index.json")
    result.add_argument("--checkpoint-cache", required=True, type=Path)
    result.add_argument("--receipt", required=True, type=Path, help="Audit JSON outside checkpoint cache")
    result.add_argument("--verify-only", action="store_true", help="Hash local original files; no OSS requests/downloads")
    result.add_argument("--oss-endpoint", default="https://s3-internal.cn-north-1.jdcloud-oss.com")
    result.add_argument("--oss-region", default="cn-north-1")
    result.add_argument("--oss-profile", help="Optional AWS profile; otherwise standard worker provider chain")
    return result


def main() -> int:
    args = parser().parse_args()
    try:
        report = prepare(args)
    except Exception as error:
        message = str(error) if isinstance(error, ValidationError) else type(error).__name__
        print("Model preparation failed: " + message, file=sys.stderr)
        return 1
    print(json.dumps(dict(status=report["status"], task=args.task,
                          file_count=report["file_count"], receipt=str(args.receipt)), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
