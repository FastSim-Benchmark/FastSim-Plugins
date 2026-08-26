from __future__ import annotations

import hashlib

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_model.catalog import component_index
from fastsim_plugin_model.factory import plugin_factory


def test_catalog_preserves_released_hosts_and_publishes_a7_host() -> None:
    index = component_index()
    shell_manifest = index.with_name("model-0.1.0.yaml")
    earlier_host_manifest = index.with_name("model-0.2.0.yaml")
    previous_host_manifest = index.with_name("model-0.2.1.yaml")
    host_manifest = index.with_name("model.yaml")
    shell_digest = hashlib.sha256(shell_manifest.read_bytes()).hexdigest()
    earlier_host_digest = hashlib.sha256(earlier_host_manifest.read_bytes()).hexdigest()
    previous_host_digest = hashlib.sha256(previous_host_manifest.read_bytes()).hexdigest()
    host_digest = hashlib.sha256(host_manifest.read_bytes()).hexdigest()
    assert shell_digest == "c63a995bc3a1073a85a9ad12d7b851e27b8da13db5bfe576f2568661686369c3"
    assert earlier_host_digest == "ec7f63fb2577cff46427e3bd9cc16bfca3facce04d84f4b32de0472dbc5c5b98"
    assert previous_host_digest == "86b30212f22aecd20097465a9a83eb327a8983387960277220d6951d67aec793"
    assert host_digest == "2d7f0a6d0d3c5f5b33d5c3e796abbf78bbe800588cfbf81bd7f42e0d1a00fe2b"
    text = index.read_text(encoding="utf-8")
    assert "stable: 0.2.2" in text
    assert shell_digest in text and earlier_host_digest in text and previous_host_digest in text and host_digest in text


def test_factory_and_manifest_publish_the_same_a7_host_release() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/model"
    assert descriptor.plugin_version == "0.2.2"
    path = component_index().with_name("model.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-model",
    )
    assert manifest.identity == "plugin://fastsim/model"
    assert str(manifest.version) == "0.2.2"
