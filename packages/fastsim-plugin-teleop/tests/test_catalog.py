from __future__ import annotations

import hashlib

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_teleop.catalog import component_index
from fastsim_plugin_teleop.factory import plugin_factory


def test_catalog_preserves_released_shell_and_publishes_host_as_new_version() -> None:
    index = component_index()
    shell_manifest = index.with_name("teleop-0.1.0.yaml")
    earlier_host_manifest = index.with_name("teleop-0.2.0.yaml")
    previous_host_manifest = index.with_name("teleop-0.2.1.yaml")
    prior_archive_manifest = index.with_name("teleop-0.2.2.yaml")
    latest_archive_manifest = index.with_name("teleop-0.2.3.yaml")
    a10_archive_manifest = index.with_name("teleop-0.2.4.yaml")
    a11_archive_manifest = index.with_name("teleop-0.2.5.yaml")
    a12_archive_manifest = index.with_name("teleop-0.2.6.yaml")
    a15_archive_manifest = index.with_name("teleop-0.2.7.yaml")
    host_manifest = index.with_name("teleop.yaml")
    shell_digest = hashlib.sha256(shell_manifest.read_bytes()).hexdigest()
    earlier_host_digest = hashlib.sha256(earlier_host_manifest.read_bytes()).hexdigest()
    previous_host_digest = hashlib.sha256(previous_host_manifest.read_bytes()).hexdigest()
    prior_archive_digest = hashlib.sha256(prior_archive_manifest.read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256(latest_archive_manifest.read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256(a10_archive_manifest.read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256(a11_archive_manifest.read_bytes()).hexdigest()
    a12_archive_digest = hashlib.sha256(a12_archive_manifest.read_bytes()).hexdigest()
    a15_archive_digest = hashlib.sha256(a15_archive_manifest.read_bytes()).hexdigest()
    host_digest = hashlib.sha256(host_manifest.read_bytes()).hexdigest()
    assert shell_digest == "89448ce18e9f060fbf9e60e3187b2262ea99d547f0ccdc3ad21d1fb34af26ac5"
    assert earlier_host_digest == "d586057598f5424e1463f0c78750f422145ab6f85b3c692d1f0a943bffe25d6d"
    assert previous_host_digest == "b5588916b05d7cf2c181176ffc60f51c3cb151861e615b84bbf384575cd7d65f"
    assert prior_archive_digest == "9d6af38c058d99442041a2534da38b3e5db2c3fd6368b004ebaf294cd1d3ed8e"
    assert latest_archive_digest == "8941623630354c62964adc4021200381b0200c74609e73d1aff1fd58c9d13599"
    assert a10_archive_digest == "7f761b366bc1e15d687d2edbcf3627fbdaf51ae9f15d190fcd2ba506ae1e3ecf"
    assert a11_archive_digest == "3531609eea598f32d0b2adb45736a0339a788a8bf8afd4b61655d682265bda45"
    assert a12_archive_digest == "6f59fe64d8c0b7a467165bbfc8c2d8eede8ec5315c7c67419600d44f8b7d1af9"
    assert a15_archive_digest == "2169ec25836b415ee531441e84fb5c77fd8952db4d45613fec3d596af1ec38d5"
    assert host_digest == "2383878a2a6022bc4d1184a1242bfa00f0e745f36b564d335006a5c3f4138d0d"
    text = index.read_text(encoding="utf-8")
    assert "stable: 0.2.8" in text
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
            a12_archive_digest,
            a15_archive_digest,
            host_digest,
        )
    )
    manifest = host_manifest.read_text(encoding="utf-8")
    assert "selectors: [observations.channels.*]" in manifest
    assert "required: [control, control.targets, event.publish]" in manifest


def test_factory_descriptor_matches_the_host_component() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/teleop"
    assert descriptor.plugin_version == "0.2.8"


def test_host_manifest_satisfies_the_current_core_plugin_contract() -> None:
    path = component_index().with_name("teleop.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-teleop",
    )
    assert manifest.identity == "plugin://fastsim/teleop"
    assert str(manifest.version) == "0.2.8"
