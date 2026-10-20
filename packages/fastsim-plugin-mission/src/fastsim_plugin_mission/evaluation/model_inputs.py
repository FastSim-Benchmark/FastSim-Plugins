"""Stage remote model resources and a traceable serving-only checkpoint view."""

from __future__ import annotations

import argparse
import json
import os
import posixpath
import tempfile
from pathlib import Path

from .artifacts import sha256, write_json


def model_resource_path(value):
    """Keep model manifest downloads inside their destination directory."""
    if not isinstance(value, str) or not value or "\x00" in value or "\\" in value:
        raise ValueError("Invalid model resource path")
    value = posixpath.normpath(value)
    if value in {".", ".."} or value.startswith(("/", "../")):
        raise ValueError("Model resource path escapes its worker cache")
    return value


def serving_checkpoint_view(source, destination):
    """Keep original bytes; remove only the declared training loader selector.

    Dataset identity, normalization routing and policy settings remain intact.
    All links point into this worker's verified checkpoint, never another host.
    """
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if destination.exists():
        raise ValueError("Serving checkpoint view already exists")
    document = json.loads((source / "train_config.json").read_text())
    removed = []
    for index, item in enumerate(document.get("dataset_mixture", {}).get("datasets", [])):
        if "dataset_class" in item:
            removed.append(
                dict(path=f"dataset_mixture.datasets.{index}.dataset_class", value=item.pop("dataset_class"))
            )
    destination.mkdir(parents=True)
    rows = []
    for path in sorted(source.rglob("*")):
        if not path.is_file():
            continue
        relative = path.relative_to(source)
        if any(part.startswith(".") for part in relative.parts) or path.name.endswith(".part"):
            continue
        if not path.resolve().is_relative_to(source):
            raise ValueError("Checkpoint contains a link outside its verified worker cache")
        target = destination / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if str(relative) == "train_config.json":
            target.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n")
        else:
            target.symlink_to(path)
        rows.append(
            dict(
                path=str(relative),
                source_sha256=sha256(path),
                serving_sha256=sha256(target),
                projected=str(relative) == "train_config.json",
            )
        )
    audit = dict(
        schema="fastsim-serving-checkpoint-view/1",
        original=str(source),
        serving=str(destination),
        removed_training_fields=removed,
        files=rows,
    )
    write_json(destination / "serving-view-audit.json", audit)
    return audit


def download_model_manifest(manifest, destination, *, connection=None):
    from .oss import download, make_client

    document = json.loads(Path(manifest).read_text())
    destination = Path(destination).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    client = make_client(connection or {})
    root = document.get("root_uri", document.get("checkpoint_uri", ""))
    receipts = []
    for row in document["files"]:
        relative = model_resource_path(row["path"])
        uri = row.get("uri") or root.rstrip("/") + "/" + relative
        if not row.get("sha256"):
            raise ValueError("Model resource manifest must pin SHA256")
        target = destination / relative
        if target.is_file() and sha256(target) == row["sha256"]:
            receipt = dict(uri=uri, sha256=row["sha256"], local=str(target), cache_hit=True)
        elif row.get("bytes", 0) > 64 * 1024 * 1024:
            receipt = _download_large_model(client, uri, target, row)
        else:
            receipt = download(client, uri, target, expected_sha256=row["sha256"], expected_bytes=row.get("bytes"))
        receipts.append(dict(receipt, path=relative))
        print("MODEL_RESOURCE", relative, row["sha256"], flush=True)
    audit = dict(schema="fastsim-model-resource-download/1", files=receipts)
    write_json(destination / "download-audit.json", audit)
    return audit


def _download_large_model(client, uri, target, row):
    """Use the SDK's bounded parallel range reader; publish only verified bytes."""
    from boto3.s3.transfer import TransferConfig

    from .oss import split_uri

    bucket, key = split_uri(uri)
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".model-", suffix=".part", dir=target.parent)
    os.close(fd)
    try:
        client.download_file(
            bucket,
            key,
            temporary,
            Config=TransferConfig(
                multipart_threshold=64 * 1024 * 1024,
                multipart_chunksize=16 * 1024 * 1024,
                max_concurrency=12,
                use_threads=True,
            ),
        )
        if Path(temporary).stat().st_size != row["bytes"] or sha256(temporary) != row["sha256"]:
            raise ValueError("Downloaded model resource size/SHA256 mismatch: " + uri)
        os.replace(temporary, target)
        return dict(uri=uri, sha256=row["sha256"], bytes=row["bytes"], cache_hit=False)
    finally:
        Path(temporary).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    view = sub.add_parser("serving-view")
    view.add_argument("checkpoint", type=Path)
    view.add_argument("--output", type=Path, required=True)
    fetch = sub.add_parser("download")
    fetch.add_argument("manifest", type=Path)
    fetch.add_argument("--output", type=Path, required=True)
    fetch.add_argument("--endpoint")
    fetch.add_argument("--credentials-file", type=Path)
    args = parser.parse_args()
    if args.command == "serving-view":
        audit = serving_checkpoint_view(args.checkpoint, args.output)
        print("SERVING_VIEW", args.output.resolve(), len(audit["removed_training_fields"]), flush=True)
    else:
        connection = {}
        if args.endpoint:
            connection["endpoint_url"] = args.endpoint
        if args.credentials_file:
            connection["credentials_file"] = str(args.credentials_file.resolve())
        download_model_manifest(args.manifest, args.output, connection=connection)


if __name__ == "__main__":
    main()
