from __future__ import annotations

import hashlib
from pathlib import Path

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_visualizer.catalog import component_index
from fastsim_plugin_visualizer.factory import plugin_factory


def test_manifest_digest_contract_and_factory_share_one_release_identity() -> None:
    index = component_index()
    manifest_path = index.with_name("visualizer.yaml")
    digest = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    assert digest in index.read_text(encoding="utf-8")

    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/visualizer"
    assert descriptor.plugin_version == "0.1.0"


def test_manifest_validates_camera_demand_and_disabled_by_default_contract() -> None:
    path = component_index().with_name("visualizer.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-visualizer",
    )
    assert manifest.identity == "plugin://fastsim/visualizer"
    assert str(manifest.version) == "0.1.0"
    text = path.read_text(encoding="utf-8")
    assert "enabled: false" in text
    assert "web.cameras.*" in text
    assert "- observations" in text


def test_metadata_uses_public_author_identity() -> None:
    metadata = (Path(__file__).resolve().parents[1] / "pyproject.toml").read_text(encoding="utf-8")
    assert 'authors = [{ name = "Hofee", email = "lexhofee@gmail.com" }]' in metadata
