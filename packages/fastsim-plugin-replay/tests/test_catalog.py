from __future__ import annotations

import hashlib

from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_replay.catalog import component_index
from fastsim_plugin_replay.factory import plugin_factory


def test_catalog_digest_and_frozen_runtime_contract() -> None:
    index = component_index()
    manifest = index.with_name("replay.yaml")
    digest = hashlib.sha256(manifest.read_bytes()).hexdigest()
    assert digest == "327eda9b41a4f49a35ef7e6e23b39f2fffa39ab95919aa938ea19d4fd24e2cf8"
    index_text = index.read_text(encoding="utf-8")
    manifest_text = manifest.read_text(encoding="utf-8")
    assert digest in index_text
    assert "id: plugin://fastsim/replay" in manifest_text
    assert "role: control_producer" in manifest_text
    assert "recording:" in manifest_text
    for service in (
        "artifact.read",
        "control",
        "control.targets",
        "event.publish",
        "run.lifecycle",
        "run.manifest",
    ):
        assert service in manifest_text


def test_factory_descriptor_is_the_exact_core_spi_value() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/replay"
    assert descriptor.plugin_version == "0.1.0"
    assert descriptor.api_version == "fastsim-plugin-runtime/1"
