"""Portable, lossless static appearance and content-addressed texture assets."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path
from urllib.parse import unquote, urlparse

APPEARANCE_ASSET_ID = "scene.appearance.index"
APPEARANCE_CODEC = "fastsim-appearance-json-v1"
MAX_TEXTURE_BYTES = 64 << 20


def embed_appearance(snapshot: dict) -> tuple[bytes, dict[str, bytes]]:
    payload = copy.deepcopy(snapshot)
    if payload.get("schema") != "unirobosim.appearance/1":
        raise ValueError("unsupported appearance schema")
    assets: dict[str, bytes] = {}
    for material in payload["materials"]:
        for texture in material.get("textures", ()):
            uri = texture["uri"]
            parsed = urlparse(uri)
            if parsed.scheme not in ("", "file") or parsed.netloc:
                raise ValueError("appearance capture requires resolved local texture bytes")
            path = Path(unquote(parsed.path) if parsed.scheme else uri)
            with path.open("rb") as stream:
                data = stream.read(MAX_TEXTURE_BYTES + 1)
            if len(data) > MAX_TEXTURE_BYTES:
                raise ValueError("appearance texture exceeds 64 MiB limit")
            if not data.startswith(b"\x89PNG\r\n\x1a\n"):
                raise ValueError("unsupported texture encoding (requires PNG)")
            digest = hashlib.sha256(data).hexdigest()
            if texture.get("sha256") not in (None, digest):
                raise ValueError("appearance texture digest changed during capture")
            name = "scene.appearance.texture." + digest
            assets[name] = data
            texture["sha256"] = digest
            texture["uri"] = "fsr-asset:" + name
    return json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode(), assets


def restore_appearance(index: bytes, resources: dict[str, bytes], directory: Path) -> dict:
    payload = json.loads(index)
    if payload.get("schema") != "unirobosim.appearance/1":
        raise ValueError("unsupported appearance schema")
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    for material in payload["materials"]:
        for texture in material.get("textures", ()):
            uri = texture["uri"]
            if not uri.startswith("fsr-asset:"):
                raise ValueError("recorded texture is not embedded")
            name = uri.removeprefix("fsr-asset:")
            data = resources[name]
            digest = hashlib.sha256(data).hexdigest()
            if digest != texture.get("sha256") or name != "scene.appearance.texture." + digest:
                raise ValueError("embedded appearance texture digest mismatch")
            # PNG is the supported v1 portable texture interchange.
            if not data.startswith(b"\x89PNG\r\n\x1a\n"):
                raise ValueError("unsupported embedded texture encoding (requires PNG)")
            path = directory / (digest + ".png")
            path.write_bytes(data)
            texture["uri"] = str(path.resolve())
    return payload


def read_appearance_assets(reader: object) -> tuple[bytes, dict[str, bytes]] | None:
    if APPEARANCE_ASSET_ID not in reader.assets:
        return None
    metadata, index = reader.read_asset(APPEARANCE_ASSET_ID)
    if metadata.get("payload_codec") != APPEARANCE_CODEC:
        raise ValueError("unsupported appearance asset codec")
    data = json.loads(index)
    resources = {}
    for material in data["materials"]:
        for texture in material.get("textures", ()):
            uri = texture["uri"]
            if not uri.startswith("fsr-asset:"):
                raise ValueError("recorded texture is not embedded")
            name = uri.removeprefix("fsr-asset:")
            _, resources[name] = reader.read_asset(name)
    return index, resources
