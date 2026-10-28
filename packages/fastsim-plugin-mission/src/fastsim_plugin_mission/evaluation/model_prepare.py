"""Stage RPL-declared serving inputs in a worker; never select model semantics.

The RPL sidecar pins every byte, including the selected raw checkpoint.  A
worker receipt records relocation; it is not an official checkpoint export.
Simulation assets, Run YAML and scoring are outside this module.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import struct
import tempfile

import yaml

from .artifacts import sha256, write_json
from .model_inputs import _download_large_model
from .oss import download, make_client, split_uri

SCHEMA = "rpl-serving-inputs/1"


def _digest(value):
    if not isinstance(value, str) or re.fullmatch(r"[0-9a-f]{64}", value) is None:
        raise ValueError("Serving inputs require a lowercase SHA256")
    return value


def _relative(value):
    if (not isinstance(value, str) or not value or "\\" in value or "\x00" in value
            or Path(value).is_absolute() or any(p in ("", ".", "..") for p in value.split("/"))):
        raise ValueError("Unsafe serving input path")
    return value


def _repository_file(root, record):
    path = (root / _relative(record["repository_path"])).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError("Serving input is outside the selected RPL repository")
    _verify(path, record)
    return path


def _verify(path, record):
    expected = _digest(record.get("sha256"))
    size = record.get("size")
    if type(size) is not int or size < 0:
        raise ValueError("Serving input size must be an explicit nonnegative integer")
    if path.stat().st_size != size or sha256(path) != expected:
        raise ValueError("Serving input size/SHA256 mismatch: " + path.name)


def _atomic_copy(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".serving-", dir=target.parent)
    os.close(fd)
    try:
        shutil.copyfile(source, temporary)
        os.replace(temporary, target)
    finally:
        Path(temporary).unlink(missing_ok=True)


def tensor_contract(path):
    """Read safetensors structure and normalization bytes without loading tensors."""
    with Path(path).open("rb") as stream:
        raw = stream.read(8)
        if len(raw) != 8:
            raise ValueError("Truncated safetensors header")
        size = struct.unpack("<Q", raw)[0]
        if size < 2 or size > 64 * 1024 * 1024:
            raise ValueError("Invalid safetensors header size")
        header = json.loads(stream.read(size))
        rows, normalization = [], []
        for name, row in sorted(header.items()):
            if name == "__metadata__":
                continue
            rows.append(dict(name=name, dtype=row["dtype"], shape=row["shape"]))
            if name.startswith(("normalize_", "unnormalize_")):
                start, end = row["data_offsets"]
                if type(start) is not int or type(end) is not int or not 0 <= start <= end:
                    raise ValueError("Invalid normalization offsets")
                stream.seek(8 + size + start)
                data = stream.read(end - start)
                if len(data) != end - start:
                    raise ValueError("Truncated normalization tensor")
                normalization.append(dict(name=name, dtype=row["dtype"], shape=row["shape"],
                                          sha256=hashlib.sha256(data).hexdigest()))
    encoded = json.dumps(rows, sort_keys=True, separators=(",", ":")).encode()
    return dict(tensor_count=len(rows), tensor_schema_sha256=hashlib.sha256(encoded).hexdigest(),
                normalization_buffers=normalization)


def _official_validator(root):
    path = root / "src/robot_policy_lab/infer_config.py"
    spec = importlib.util.spec_from_file_location("_rpl_serving_prepare_validation", path)
    if spec is None or spec.loader is None:
        raise ValueError("RPL official validator is unavailable")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.validate


def prepare_model(*, repository_root, model_inputs, checkpoint_uri, checkpoint_cache,
                  output_directory, case_name=None, connection=None, offline=False):
    """Verify a published RPL declaration and stage one selected worker entry.

    ``offline`` permits only already verified worker checkpoint files. Repository
    metadata is always copied from the selected RPL commit and checked by hash.
    """
    root = Path(repository_root).expanduser().resolve()
    manifest_path = (root / Path(model_inputs)).resolve()
    if not manifest_path.is_relative_to(root):
        raise ValueError("Model inputs sidecar must belong to the selected RPL repository")
    document = json.loads(manifest_path.read_text())
    if document.get("schema") != SCHEMA:
        raise ValueError("Unsupported RPL serving inputs schema")
    if not isinstance(checkpoint_uri, str) or not checkpoint_uri.strip():
        raise ValueError("checkpoint_uri is required")
    split_uri(checkpoint_uri)
    entry_path = _repository_file(root, document["entry"])
    inference_path = _repository_file(root, document["inference"])
    instruction = document.get("instruction")
    if not isinstance(instruction, str) or not instruction.strip() or not document.get("provenance"):
        raise ValueError("RPL declaration must provide an instruction and publisher provenance")
    entry = yaml.safe_load(entry_path.read_text())
    validate = _official_validator(root)
    validate(entry)
    cases = entry["cases"]
    if case_name is None and len(cases) != 1:
        raise ValueError("Select an explicit --case for a multi-case RPL entry")
    selected = cases if case_name is None else [row for row in cases if row["name"] == case_name]
    if len(selected) != 1:
        raise ValueError("Selected RPL case is missing or ambiguous")
    files = document.get("files")
    if not isinstance(files, list) or not files:
        raise ValueError("RPL serving inputs need an explicit file contract")
    names = [_relative(row["path"]) for row in files]
    if len(names) != len(set(names)) or not {"model.safetensors", "train_config.json"} <= set(names):
        raise ValueError("Serving file contract is duplicate or incomplete")
    # Validate all declared repository inputs before any remote transfer.
    for row in files:
        _digest(row.get("sha256"))
        if type(row.get("size")) is not int or row["size"] < 0:
            raise ValueError("Serving input size must be an explicit nonnegative integer")
        if row.get("source") == "checkpoint":
            if "repository_path" in row:
                raise ValueError("Serving input cannot have two resource authorities")
        elif "repository_path" in row:
            _repository_file(root, row)
        else:
            raise ValueError("Serving input needs checkpoint or repository authority")
    cache, output = Path(checkpoint_cache).expanduser().resolve(), Path(output_directory).expanduser().resolve()
    if output.is_relative_to(cache) or cache.is_relative_to(output):
        raise ValueError("Prepared output and checkpoint cache must be separate directories")
    if output == root or root.is_relative_to(output) or output.is_relative_to(root):
        raise ValueError("Prepared output must not modify the RPL repository")
    cache.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)
    client, receipts = None, []
    for row in files:
        target = cache / row["path"]
        if not target.resolve().is_relative_to(cache):
            raise ValueError("Serving input cache symlink escapes worker directory")
        hit = target.is_file()
        if hit:
            _verify(target, row)
        elif row.get("source") == "checkpoint":
            if offline:
                raise ValueError("Offline checkpoint file is unavailable: " + row["path"])
            client = client or make_client(connection or {})
            uri = checkpoint_uri.rstrip("/") + "/" + row["path"]
            if row["size"] > 64 * 1024 * 1024:
                _download_large_model(client, uri, target, dict(row, bytes=row["size"]))
            else:
                download(client, uri, target, expected_sha256=row["sha256"], expected_bytes=row["size"])
        else:
            _atomic_copy(_repository_file(root, row), target)
        if not hit:
            _verify(target, row)
        receipts.append(dict(path=row["path"], sha256=row["sha256"], size=row["size"], cache_hit=hit,
                             source=(checkpoint_uri.rstrip("/") + "/" + row["path"]
                                     if row.get("source") == "checkpoint" else "rpl:" + row["repository_path"])))
    actual_contract = tensor_contract(cache / "model.safetensors")
    if actual_contract != document.get("model_contract"):
        raise ValueError("Selected checkpoint tensor/normalization contract differs from RPL declaration")
    # Only metadata locators are omitted. No action/timing/execution field changes.
    inference = yaml.safe_load(inference_path.read_text())
    removed = {key: inference.pop(key) for key in ("scene", "dataset") if key in inference}
    projected_path = output / "inference.yaml"
    projected_path.write_text(yaml.safe_dump(inference, sort_keys=False))
    content = dict(schema="fastsim-rpl-model-content/1", authority="deployment_content_receipt",
                   model="pi05", checkpoint_uri=checkpoint_uri, instruction=instruction,
                   instruction_evidence=document["provenance"].get("instruction"),
                   files=[{key: row[key] for key in ("path", "sha256", "size")} for row in receipts],
                   provenance=dict(rpl_serving_inputs=dict(repository_path=str(manifest_path.relative_to(root)),
                        sha256=sha256(manifest_path)), publisher=document["provenance"],
                        original_inference_sha256=sha256(inference_path),
                        serving_inference_sha256=sha256(projected_path), omitted_metadata_fields=sorted(removed)))
    content_path = output / "model-content.json"
    write_json(content_path, content)
    generated = copy.deepcopy(entry)
    generated["cases"] = copy.deepcopy(selected)
    generated["policy"] = dict(model="pi05", checkpoint=checkpoint_uri)
    for case in [generated.setdefault("defaults", {}), *generated["cases"]]:
        case["inference_config"] = str(projected_path)
        case["inference_config_sha256"] = sha256(projected_path)
    validate(generated)
    generated["model_artifacts"] = dict(uri=str(content_path), sha256=sha256(content_path))
    entry_output = output / "model.rpl.yaml"
    entry_output.write_text(yaml.safe_dump(generated, sort_keys=False, allow_unicode=True))
    audit = dict(schema="fastsim-rpl-model-preparation/1", authority="deployment_preparation_receipt",
                 repository=str(root), model_inputs_sha256=sha256(manifest_path),
                 source_entry_sha256=sha256(entry_path), selected_case=selected[0]["name"],
                 checkpoint_uri=checkpoint_uri, checkpoint_directory=str(cache), files=receipts,
                 model_contract=actual_contract, inference_projection=dict(
                    original_sha256=sha256(inference_path), derived_sha256=sha256(projected_path),
                    omitted_metadata_fields=sorted(removed)),
                 entry=dict(local=str(entry_output), sha256=sha256(entry_output)),
                 model_artifacts=dict(local=str(content_path), sha256=sha256(content_path)),
                 instruction=instruction, scoring_or_simulation_assets_modified=False)
    write_json(output / "prepare-receipt.json", audit)
    write_json(output / "selection.json", dict(schema="fastsim-rpl-prepared-selection/1",
        rpl_inference=dict(uri=str(entry_output), sha256=sha256(entry_output),
                           instruction=instruction, checkpoint_uri=checkpoint_uri),
        checkpoint_directory=dict(local=str(cache)),
        model_artifacts=dict(uri=str(content_path), sha256=sha256(content_path)),
        preparation_receipt=dict(uri=str(output / "prepare-receipt.json"),
                                 sha256=sha256(output / "prepare-receipt.json"))))
    return audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repository-root", required=True, type=Path)
    parser.add_argument("--model-inputs", required=True, help="Repository-relative RPL serving-inputs JSON")
    parser.add_argument("--checkpoint-uri", required=True)
    parser.add_argument("--checkpoint-cache", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--case")
    parser.add_argument("--offline", action="store_true")
    parser.add_argument("--endpoint")
    parser.add_argument("--region", default="cn-north-1")
    parser.add_argument("--profile")
    parser.add_argument("--credentials-file", type=Path)
    args = parser.parse_args()
    connection = dict(region_name=args.region)
    for source, target in (("endpoint", "endpoint_url"), ("profile", "profile"), ("credentials_file", "credentials_file")):
        if getattr(args, source):
            connection[target] = str(getattr(args, source))
    audit = prepare_model(repository_root=args.repository_root, model_inputs=args.model_inputs,
        checkpoint_uri=args.checkpoint_uri, checkpoint_cache=args.checkpoint_cache, output_directory=args.output,
        case_name=args.case, connection=connection, offline=args.offline)
    print(json.dumps(dict(entry=audit["entry"], checkpoint_directory=audit["checkpoint_directory"],
                          instruction=audit["instruction"]), ensure_ascii=False))


if __name__ == "__main__":
    main()
