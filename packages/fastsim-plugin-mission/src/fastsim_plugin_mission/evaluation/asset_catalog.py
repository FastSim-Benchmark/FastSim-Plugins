"""Resolve logical asset paths and pinned hashes from an OSS release or directory."""
from __future__ import annotations

import fcntl
import hashlib
import json
import posixpath
import re
import shutil
from pathlib import Path
from urllib.parse import urlsplit

import yaml

from .artifacts import sha256, write_json
from .oss import download, list_objects, make_client, pinned_digest, split_uri

CONTENT_OBJECT = re.compile(r"(?:^|/)\.objects/([^/]+)/([a-f0-9]{64})/(.+)$")


def logical_path(value):
    if not isinstance(value, str) or not value or "\x00" in value or "\\" in value:
        raise ValueError("Invalid logical asset path")
    value = posixpath.normpath(value)
    if value in {".", ".."} or value.startswith(("/", "../")):
        raise ValueError("Asset path escapes its worker cache")
    return value


def namespace(uri):
    match = CONTENT_OBJECT.search(urlsplit(uri).path)
    return match[1] if match else None


class AssetCatalog:
    def __init__(self, settings, *, source_uri, base, client=None):
        allowed = {"root_uri", "search_roots", "cache_directory", "manifest", "registry_indexes", "connection",
                   "max_objects", "max_manifest_documents", "require_sha256", "offline", "package_roots",
                   "component_modules", "listing_prefixes"}
        if set(settings) - allowed:
            raise ValueError("Unknown asset_source settings: " + ", ".join(sorted(set(settings) - allowed)))
        self.settings = settings
        self.roots = [settings["root_uri"], *settings.get("search_roots", [])]
        self.roots = [uri.rstrip("/") + "/" for uri in self.roots]
        for uri in self.roots:
            split_uri(uri)
        self.listing_prefixes = None
        if "listing_prefixes" in settings:
            prefixes = settings["listing_prefixes"]
            if not isinstance(prefixes, list) or not prefixes:
                raise ValueError("listing_prefixes must be a nonempty list of relative directories")
            self.listing_prefixes = []
            for prefix in prefixes:
                if (not isinstance(prefix, str) or not prefix or prefix.startswith("/")
                        or any(part in {".", ".."} for part in prefix.split("/"))
                        or urlsplit(prefix).scheme or urlsplit(prefix).query or urlsplit(prefix).fragment):
                    raise ValueError("listing_prefixes must remain within the configured OSS root")
                normalized = logical_path(prefix).rstrip("/") + "/"
                if normalized not in self.listing_prefixes:
                    self.listing_prefixes.append(normalized)
        self.cache = (Path(base) / Path(settings["cache_directory"]).expanduser()).resolve()
        self.cache.mkdir(parents=True, exist_ok=True)
        self.client = client
        self.scope = namespace(source_uri)
        self.records = []
        self.receipts = {}
        self.origins = {}
        self.origin_namespaces = {}
        self._seen = set()
        self._records_by_path = {}
        self._records_by_hash = {}
        identity_fields = dict(roots=self.roots, manifest=settings.get("manifest"))
        if self.listing_prefixes is not None:
            identity_fields["listing_prefixes"] = self.listing_prefixes
        identity = hashlib.sha256(json.dumps(identity_fields,
                                            sort_keys=True).encode()).hexdigest()
        self.inventory = self.cache / "catalogs" / identity / "inventory.json"
        if settings.get("offline"):
            if not self.inventory.is_file():
                raise ValueError("Offline asset_source requires a previously verified catalog cache")
            rows = json.loads(self.inventory.read_text())["files"]
        elif settings.get("manifest"):
            item = settings["manifest"]
            item = item if isinstance(item, dict) else dict(uri=item)
            destination = self.inventory.parent / "release-manifest.json"
            receipt = download(self.get_client(), item["uri"], destination, expected_sha256=item.get("sha256"))
            document = json.loads(destination.read_text())
            if document.get("schema") != "fastsim-asset-manifest/1":
                raise ValueError("Expected fastsim-asset-manifest/1")
            rows = document["files"]
            self.manifest_receipt = receipt
        else:
            rows = []
            limit = settings.get("max_objects", 2000000)
            if type(limit) is not int or limit <= 0:
                raise ValueError("max_objects must be a positive integer")
            listed_uris = set()
            for root in self.roots:
                for prefix in self.listing_prefixes or [""]:
                    listing_root = root + prefix
                    for record in list_objects(self.get_client(), listing_root, max_objects=limit):
                        if not record["uri"].startswith(listing_root):
                            raise ValueError("OSS listing returned an object outside its configured prefix")
                        if record["uri"] in listed_uris:
                            continue
                        listed_uris.add(record["uri"])
                        match = CONTENT_OBJECT.search(urlsplit(record["uri"]).path)
                        # The query prefix narrows discovery only. Plain asset
                        # paths remain relative to the original library root.
                        relative = match[3] if match else record["uri"][len(root):]
                        rows.append(dict(record, path=relative,
                                         sha256=match[2] if match else None,
                                         namespace=match[1] if match else None))
                        if len(rows) > limit:
                            raise ValueError("Asset listing limit exceeded across configured roots and prefixes")
        for item in rows:
            row = dict(item)
            row["path"] = logical_path(row["path"])
            split_uri(row["uri"])
            if not any(row["uri"].startswith(root) for root in self.roots):
                raise ValueError("Asset manifest object lies outside configured OSS roots: " + row["uri"])
            match = CONTENT_OBJECT.search(urlsplit(row["uri"]).path)
            if match:
                if row.get("sha256") and row["sha256"] != match[2]:
                    raise ValueError("Manifest SHA256 conflicts with content-addressed URI")
                row["sha256"] = match[2]
                row.setdefault("namespace", match[1])
            digest = row.get("sha256")
            if digest is not None and not re.fullmatch(r"[a-f0-9]{64}", digest):
                raise ValueError("Invalid asset SHA256")
            self.records.append(row)
            self._records_by_path.setdefault(row["path"], []).append(row)
            if digest:
                self._records_by_hash.setdefault(digest, []).append(row)
        if not settings.get("offline"):
            write_json(self.inventory, dict(schema="fastsim-oss-asset-catalog/1", roots=self.roots,
                                           listing_prefixes=self.listing_prefixes, files=self.records))

    def get_client(self):
        if self.settings.get("offline"):
            raise ValueError("Offline mode cannot access OSS")
        if self.client is None:
            self.client = make_client(self.settings.get("connection"))
        return self.client

    def find(self, path, digest=None, *, scope_hint=None):
        path = logical_path(path)
        rows = self._records_by_path.get(path, [])
        if digest:
            exact = [row for row in rows if row.get("sha256") == digest]
            rows = exact or self._records_by_hash.get(digest, []) or rows
        scope = scope_hint or self.scope
        scoped = [row for row in rows if scope and row.get("namespace") == scope]
        rows = scoped or rows
        if not rows:
            raise FileNotFoundError("OSS release has no asset mapping for " + path +
                                    (" (SHA256 " + digest + ")" if digest else ""))
        identities = {row.get("sha256") or row["uri"] for row in rows}
        if len(identities) != 1 and not digest:
            raise ValueError("Ambiguous unpinned OSS asset; publish a SHA256 release mapping: " + path)
        return sorted(rows, key=lambda row: row["uri"])[0]

    def read(self, row, digest=None):
        expected = pinned_digest(row["uri"], digest or row.get("sha256"))
        if self.settings.get("require_sha256", False) and not expected:
            raise ValueError("Asset has no published SHA256: " + row["uri"])
        identity = expected or hashlib.sha256((row["uri"] + str(row.get("etag"))).encode()).hexdigest()
        folder = self.cache / "blobs"
        folder.mkdir(exist_ok=True)
        blob = folder / identity
        metadata = folder / (identity + ".json")
        with (folder / (identity + ".lock")).open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            prior = json.loads(metadata.read_text()) if metadata.is_file() else None
            cached = blob.is_file() and prior and sha256(blob) == prior["sha256"]
            if cached and (expected is None or prior["sha256"] == expected):
                return blob, dict(prior, uri=row["uri"], cache_origin_uri=prior["uri"], cache_hit=True)
            if self.settings.get("offline"):
                raise ValueError("Offline asset blob is missing or corrupt: " + row["uri"])
            receipt = download(self.get_client(), row["uri"], blob, expected_sha256=expected,
                               expected_bytes=row.get("bytes"), etag=row.get("etag"))
            write_json(metadata, receipt)
            return blob, dict(receipt, cache_hit=False)

    def stage(self, path, root, *, digest=None, lookup=None, requested_by=None, scope_hint=None):
        path = logical_path(path)
        row = self.find(lookup or path, digest, scope_hint=scope_hint)
        blob, receipt = self.read(row, digest)
        destination = (Path(root) / path).resolve()
        if not destination.is_relative_to(Path(root).resolve()):
            raise ValueError("Asset symlink escapes worker cache")
        if destination in self.receipts and self.receipts[destination]["sha256"] != receipt["sha256"]:
            raise ValueError("Two required asset versions occupy the same logical path: " + path)
        if destination.is_file() and sha256(destination) != receipt["sha256"]:
            raise ValueError("Prepared asset conflicts with its release mapping: " + path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.exists():
            # Independent files keep later simulator writes away from verified blobs.
            shutil.copyfile(blob, destination)
        self.origins[destination] = row["path"]
        self.origin_namespaces[destination] = row.get("namespace")
        self.receipts[destination] = dict(receipt, path=path, expected_sha256=digest or row.get("sha256"),
                                          verification="published_sha256" if digest or row.get("sha256")
                                          else "etag_and_observed_sha256", requested_by=requested_by)
        return destination

    def yaml_document(self, row):
        if row.get("bytes", 0) > 2 * 1024 * 1024:
            raise ValueError("Registry document exceeds 2 MiB: " + row["uri"])
        blob, _ = self.read(row)
        return yaml.safe_load(blob.read_text())
