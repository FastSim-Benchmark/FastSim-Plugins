"""Prepare a version-isolated worker asset volume and registry from OSS configuration."""
from __future__ import annotations

import copy
import fcntl
import hashlib
import json
import posixpath
from pathlib import Path

import yaml

from .artifacts import atomic_bytes, sha256, write_json
from .asset_catalog import AssetCatalog, logical_path
from .asset_dependencies import Dependencies, asset_strings
from .atomic_spec import compile_spec
from .oss import pinned_digest
from .project import create_project

ASSET_KINDS = ("robot://", "scene://", "object://", "sensor://")


def selected_components(value):
    result = set()
    if isinstance(value, dict):
        for child in value.values():
            result.update(selected_components(child))
    elif isinstance(value, list):
        for child in value:
            result.update(selected_components(child))
    elif isinstance(value, str) and value.startswith(ASSET_KINDS):
        result.add(value)
    return result


def identity(selector):
    component, mark, version = selector.rpartition("@")
    if not mark or not component or not version:
        raise ValueError("OSS admission requires version-pinned asset selectors: " + selector)
    return component, version


def discover(catalog, selectors):
    """Read native registry indexes or component manifests; never infer definitions."""
    needed = {identity(selector) for selector in selectors}
    if not needed:
        return {}
    found = {}
    candidates = []
    explicit = catalog.settings.get("registry_indexes")
    if explicit:
        for value in explicit:
            value = value if isinstance(value, dict) else dict(path=value)
            expected = value.get("sha256")
            # A directory listing knows ETag/size, but not the externally
            # published hash. Carry that pin into the read without mutating
            # shared inventory rows or silently replacing a conflicting pin.
            row = dict(catalog.find(value["path"].removeprefix("asset://"), expected))
            if expected is not None:
                expected = pinned_digest(row["uri"], expected)
                if row.get("sha256") not in {None, expected}:
                    raise ValueError("Explicit registry SHA256 conflicts with the asset catalog")
                row["sha256"] = expected
            candidates.append(row)
    else:
        # Native catalogs and generated component documents are discoverable;
        # production run graphs are not component manifests and are not fetched.
        for row in catalog.records:
            path = "/" + row["path"]
            if path.endswith((".yaml", ".yml")) and (
                Path(path).name in {"index.yaml", "index.yml"}
                or any(part in path for part in ("/components/", "/registries/", "/generated/"))
            ):
                candidates.append(row)
        candidates.sort(key=lambda row: (row.get("namespace") != catalog.scope, row["path"], row["uri"]))
    limit = catalog.settings.get("max_manifest_documents", 10000)
    unique = set()
    documents = 0

    def add(key, row, digest):
        previous = found.get(key)
        if previous is not None and previous[1] != digest:
            raise ValueError("Conflicting manifests for the same component/version: " + str(key))
        if previous is None or (
            row.get("namespace") == catalog.scope and previous[0].get("namespace") != catalog.scope
        ):
            found[key] = (row, digest)

    for row in candidates:
        record_id = row.get("sha256") or row["uri"]
        if record_id in unique:
            continue
        unique.add(record_id)
        documents += 1
        if documents > limit:
            raise ValueError("Registry discovery limit exceeded; configure asset_source.registry_indexes")
        document = catalog.yaml_document(row)
        if not isinstance(document, dict):
            continue
        schema = document.get("schema")
        if schema == "fastsim-registry-index/1":
            for component, version in needed:
                release = document.get("components", {}).get(component, {}).get("releases", {}).get(version)
                if release:
                    logical = logical_path(posixpath.join(posixpath.dirname(row["path"]), release["manifest"]))
                    add((component, version), catalog.find(logical, release["sha256"]), release["sha256"])
        elif schema == "fastsim-component/1":
            key = (document.get("id"), str(document.get("version")))
            if key in needed:
                _blob, receipt = catalog.read(row)
                add(key, row, receipt["sha256"])
        # All exact definitions are found. Their hashes remain pinned in the
        # generated registry and the preparation receipt.
    missing = needed - set(found)
    if missing:
        raise ValueError("OSS asset directory has no exact component definition for " +
                         ", ".join(component + "@" + version for component, version in sorted(missing)) +
                         "; publish the matching registry or configure registry_indexes/search_roots")
    return found


def prepare_assets(source, source_reference, configuration, episode, *, client=None):
    settings = copy.deepcopy(configuration["asset_source"])
    base = Path(configuration["config_path"]).parent
    if settings.get("connection", {}).get("credentials_file"):
        settings["connection"]["credentials_file"] = str(
            (base / Path(settings["connection"]["credentials_file"]).expanduser()).resolve()
        )
    catalog = AssetCatalog(settings, source_uri=source_reference["uri"], base=base, client=client)
    selectors = selected_components(source["scenario"]["scene"])
    selectors.update(selected_components(configuration.get("sensor_definitions", {})))
    runtime_inputs = [source["scenario"]["scene"], configuration.get("sensor_definitions", {}),
                      configuration.get("runtime_overrides", {}), configuration.get("model_plugin", {})]
    direct_assets = sorted(set(asset_strings(runtime_inputs)))
    # Each input gets its own logical tree. Shared content blobs are immutable;
    # two release versions cannot overwrite one another's relative paths.
    preparation_identity = dict(source_sha256=source_reference["sha256"], catalog_sha256=sha256(catalog.inventory),
                                selectors=sorted(selectors), runtime_assets=direct_assets,
                                registry_indexes=settings.get("registry_indexes"))
    key = hashlib.sha256(json.dumps(preparation_identity, sort_keys=True).encode()).hexdigest()
    folder = catalog.cache / "prepared" / key
    root = folder / "assets"
    root.mkdir(parents=True, exist_ok=True)
    receipt_path = folder / "asset-preparation.json"
    lock = (folder / "prepare.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    try:
        components = discover(catalog, selectors)
        index = dict(schema="fastsim-registry-index/1", components={})
        manifests = {}
        dependencies = Dependencies(catalog, root)
        backend = source.get("backend", "isaaclab")
        for (component, version), (record, digest) in sorted(components.items()):
            path = catalog.stage(record["path"], root, digest=digest, requested_by=component + "@" + version)
            document = yaml.safe_load(path.read_text())
            if document.get("id") != component or str(document.get("version")) != version:
                raise ValueError("Registry identity does not match its component manifest: " + component)
            variant = document.get("variants", {}).get(backend)
            if variant is None:
                raise ValueError("Asset has no backend variant " + backend + ": " + component)
            manifests[component + "@" + version] = path
            index_entry = index["components"].setdefault(component, dict(stable=version, releases={}))
            index_entry["releases"][version] = dict(manifest=str(path.relative_to(root)), sha256=digest)
            for resource in variant.get("resources", {}).values():
                dependencies.reference(path, resource["uri"], resource.get("sha256"))
            for reference in asset_strings(document.get("semantics", {})):
                dependencies.reference(path, "asset://" + reference)
        for reference in direct_assets:
            path = catalog.stage(reference, root, requested_by="active runtime configuration")
            dependencies.walk(path)
        index_bytes = yaml.safe_dump(index, sort_keys=False).encode()
        index_path = root / ("evaluation-registry-" + hashlib.sha256(index_bytes).hexdigest() + ".yaml")
        atomic_bytes(index_path, index_bytes)
        robots = {"robots." + name: str(manifests[robot["use"]])
                  for name, robot in source["scenario"]["scene"].get("robots", {}).items()}
        # Goal JSON is loaded only if the semantic compiler actually needs it.
        # Expert pick candidates and production planner configs are not model
        # dependencies, and therefore do not block admission.
        for _ in range(1000):
            try:
                compile_spec(source, sample_id=episode["id"], duration_s=episode["duration_s"],
                             robot_manifests=robots, asset_root=root,
                             grasp_overrides=configuration.get("scoring", {}).get("grasp_overrides"))
                break
            except FileNotFoundError as error:
                if not error.filename:
                    raise
                missing = Path(error.filename).resolve()
                if not missing.is_relative_to(root) or missing in dependencies.seen:
                    raise
                path = catalog.stage(str(missing.relative_to(root)), root, requested_by="semantic goal")
                dependencies.walk(path)
        else:
            raise ValueError("Too many external semantic goal dependencies")
        project = create_project(folder / "project.yaml", root, [index_path],
                                 component_modules=settings.get("component_modules", ()))
        project_digest = sha256(project)
        immutable_project = folder / ("project-" + project_digest + ".yaml")
        atomic_bytes(immutable_project, Path(project).read_bytes())
        receipt = dict(schema="fastsim-asset-preparation/1", status="ready", source=source_reference,
                       root_uri=settings["root_uri"], search_roots=settings.get("search_roots", []),
                       asset_root=str(root), project=str(immutable_project), project_sha256=project_digest,
                       registry=dict(path=str(index_path), sha256=sha256(index_path)),
                       components={key: dict(path=str(path), sha256=sha256(path))
                                   for key, path in manifests.items()},
                       files=list(catalog.receipts.values()),
                       release_manifest=getattr(catalog, "manifest_receipt", None))
        write_json(receipt_path, receipt)
        receipt_id = hashlib.sha256(json.dumps(receipt, sort_keys=True).encode()).hexdigest()
        immutable_receipt = folder / ("asset-preparation-" + receipt_id + ".json")
        write_json(immutable_receipt, receipt)
        return dict(asset_root=str(root), project=str(immutable_project), robot_manifests=robots,
                    asset_preparation=str(immutable_receipt), asset_preparation_sha256=sha256(immutable_receipt))
    except Exception as error:
        write_json(receipt_path, dict(schema="fastsim-asset-preparation/1", status="failed",
                                     error_type=type(error).__name__, error=str(error),
                                     source=source_reference, files=list(catalog.receipts.values())))
        raise
    finally:
        lock.close()
