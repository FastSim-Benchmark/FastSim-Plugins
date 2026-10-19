"""Walk declared resources, USD composition/textures and URDF meshes without a simulator."""
from __future__ import annotations

import json
import posixpath
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from .asset_catalog import logical_path

BUILTIN_MDL = {"OmniPBR.mdl", "OmniGlass.mdl", "OmniSurface.mdl"}


def asset_strings(value):
    if isinstance(value, dict):
        for child in value.values():
            yield from asset_strings(child)
    elif isinstance(value, list):
        for child in value:
            yield from asset_strings(child)
    elif isinstance(value, str) and value.startswith("asset://"):
        yield value.split("#", 1)[0].removeprefix("asset://")


class Dependencies:
    def __init__(self, catalog, root):
        self.catalog = catalog
        self.root = Path(root).resolve()
        self.seen = set()

    def reference(self, parent, reference, digest=None):
        scope_hint = None
        if reference in BUILTIN_MDL or reference.startswith("data:"):
            return None
        if reference.startswith("asset://"):
            relative = logical_path(reference.removeprefix("asset://").split("#", 1)[0])
            lookup = relative
        elif reference.startswith("package://"):
            package, _, suffix = reference.removeprefix("package://").partition("/")
            declared = self.catalog.settings.get("package_roots", {}).get(package)
            if declared is None:
                raise ValueError("URDF package requires asset_source.package_roots entry: " + package)
            relative = lookup = logical_path(posixpath.join(declared, suffix))
        else:
            if "://" in reference or reference.startswith("/"):
                raise ValueError("Nonportable asset reference; publish relative resources: " + reference)
            relative = logical_path(posixpath.join(str(parent.parent.relative_to(self.root)), reference))
            origin = self.catalog.origins.get(parent, str(parent.relative_to(self.root)))
            lookup = logical_path(posixpath.join(posixpath.dirname(origin), reference))
            scope_hint = self.catalog.origin_namespaces.get(parent)
        child = self.catalog.stage(relative, self.root, digest=digest, lookup=lookup, requested_by=str(parent),
                                   scope_hint=scope_hint)
        self.walk(child)
        return child

    def walk(self, path):
        path = Path(path).resolve()
        if path in self.seen:
            return
        self.seen.add(path)
        suffix = path.suffix.lower()
        if suffix in {".usd", ".usda", ".usdc"}:
            try:
                from pxr import Sdf, UsdUtils
            except ImportError:
                raise ValueError("USD asset preparation requires the simulator's pxr/Sdf Python environment") from None
            layer = Sdf.Layer.FindOrOpen(str(path))
            if layer is None:
                raise ValueError("USD layer cannot be read: " + str(path))
            # ExtractExternalReferences includes asset-valued attributes (for
            # example textures) as well as sublayers, references and payloads.
            groups = UsdUtils.ExtractExternalReferences(str(path))
            for reference in sorted({item for group in groups for item in group}):
                self.reference(path, reference)
        elif suffix in {".urdf", ".xml"}:
            for element in ET.parse(path).iter():
                for key in ("filename", "file"):
                    if element.get(key):
                        self.reference(path, element.get(key))
        elif suffix in {".yaml", ".yml", ".json", ".gltf"}:
            document = json.loads(path.read_text()) if suffix in {".json", ".gltf"} else yaml.safe_load(path.read_text())
            for reference in sorted(set(asset_strings(document))):
                self.reference(path, "asset://" + reference)
            if suffix == ".gltf":
                for item in document.get("buffers", []) + document.get("images", []):
                    if item.get("uri"):
                        self.reference(path, item["uri"])
