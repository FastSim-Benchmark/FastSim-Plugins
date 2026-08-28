from __future__ import annotations

import hashlib
from pathlib import Path

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor, run_plugin_conformance

from _fixtures import binding, config
from fastsim_plugin_interactive_debug.catalog import component_index
from fastsim_plugin_interactive_debug.factory import plugin_factory


def test_manifest_digest_index_and_factory_are_one_release_identity() -> None:
    index = component_index()
    manifest_path = index.with_name("interactive-debug.yaml")
    digest = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    index_text = index.read_text(encoding="utf-8")
    assert "stable: 0.1.2" in index_text
    assert digest in index_text

    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/interactive-debug"
    assert descriptor.plugin_version == "0.1.2"
    assert descriptor.api_version == "fastsim-plugin-runtime/1"


def test_manifest_satisfies_current_fastsim_component_contract() -> None:
    path = component_index().with_name("interactive-debug.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-interactive-debug",
    )
    assert manifest.identity == "plugin://fastsim/interactive-debug"
    assert str(manifest.version) == "0.1.2"
    text = path.read_text(encoding="utf-8")
    assert "enabled: false" in text
    assert "required: []" in text
    assert "fastsim-plugin-runtime/1" in text


def test_project_metadata_preserves_author_and_bounded_core_dependency() -> None:
    root = Path(__file__).resolve().parents[1]
    metadata = (root / "pyproject.toml").read_text(encoding="utf-8")
    assert 'authors = [{ name = "Hofee", email = "lexhofee@gmail.com" }]' in metadata
    assert "fastsim>=0.1.0a15,<0.2" in metadata


def test_disabled_factory_passes_current_core_plugin_conformance() -> None:
    report = run_plugin_conformance(plugin_factory(), binding=binding(config()))
    assert report.passed
    assert all(result.passed for result in report.results)
