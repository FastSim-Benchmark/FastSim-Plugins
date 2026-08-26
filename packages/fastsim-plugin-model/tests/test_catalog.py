from __future__ import annotations

import hashlib

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_model.catalog import component_index
from fastsim_plugin_model.factory import plugin_factory


def test_catalog_preserves_released_hosts_and_publishes_a12_host() -> None:
    index = component_index()
    shell_manifest = index.with_name("model-0.1.0.yaml")
    earlier_host_manifest = index.with_name("model-0.2.0.yaml")
    previous_host_manifest = index.with_name("model-0.2.1.yaml")
    prior_archive_manifest = index.with_name("model-0.2.2.yaml")
    latest_archive_manifest = index.with_name("model-0.2.3.yaml")
    a10_archive_manifest = index.with_name("model-0.2.4.yaml")
    a11_archive_manifest = index.with_name("model-0.2.5.yaml")
    host_manifest = index.with_name("model.yaml")
    shell_digest = hashlib.sha256(shell_manifest.read_bytes()).hexdigest()
    earlier_host_digest = hashlib.sha256(earlier_host_manifest.read_bytes()).hexdigest()
    previous_host_digest = hashlib.sha256(previous_host_manifest.read_bytes()).hexdigest()
    prior_archive_digest = hashlib.sha256(prior_archive_manifest.read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256(latest_archive_manifest.read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256(a10_archive_manifest.read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256(a11_archive_manifest.read_bytes()).hexdigest()
    host_digest = hashlib.sha256(host_manifest.read_bytes()).hexdigest()
    assert shell_digest == "c63a995bc3a1073a85a9ad12d7b851e27b8da13db5bfe576f2568661686369c3"
    assert earlier_host_digest == "ec7f63fb2577cff46427e3bd9cc16bfca3facce04d84f4b32de0472dbc5c5b98"
    assert previous_host_digest == "86b30212f22aecd20097465a9a83eb327a8983387960277220d6951d67aec793"
    assert prior_archive_digest == "2d7f0a6d0d3c5f5b33d5c3e796abbf78bbe800588cfbf81bd7f42e0d1a00fe2b"
    assert latest_archive_digest == "bfa78679713c89d1478f2bbe8c33d1934a67cef5cccce6a13187ddca209c915a"
    assert a10_archive_digest == "7112b1d4fe9e1d3739cf0ec7c2415ae3598be1d4bfb235d5d6bad3314f759848"
    assert a11_archive_digest == "908b0082c4b8541cf7898a7bf3f9175a9f2e608334a67aea70312a42c379f01a"
    assert host_digest == "b1a1c1bcfd429e02a5ec3449e2659f8540bd4bf21eb5a9ee5d1f653b06bb41d7"
    text = index.read_text(encoding="utf-8")
    assert "stable: 0.2.6" in text
    assert all(
        digest in text
        for digest in (
            shell_digest,
            earlier_host_digest,
            previous_host_digest,
            prior_archive_digest,
            latest_archive_digest,
            a10_archive_digest,
            a11_archive_digest,
            host_digest,
        )
    )


def test_factory_and_manifest_publish_the_same_a12_host_release() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/model"
    assert descriptor.plugin_version == "0.2.6"
    path = component_index().with_name("model.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-model",
    )
    assert manifest.identity == "plugin://fastsim/model"
    assert str(manifest.version) == "0.2.6"
