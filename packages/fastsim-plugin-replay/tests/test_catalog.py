from __future__ import annotations

import hashlib

from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_replay.catalog import component_index
from fastsim_plugin_replay.factory import plugin_factory


def test_catalog_digest_and_frozen_runtime_contract() -> None:
    index = component_index()
    manifest = index.with_name("replay.yaml")
    previous_release_manifest = index.with_name("replay-0.2.16.yaml")
    previous_candidate_manifest = index.with_name("replay-0.2.15.yaml")
    current_manifest_archive = index.with_name("replay-0.2.14.yaml")
    previous_current_manifest = index.with_name("replay-0.2.13.yaml")
    current_archive_manifest = index.with_name("replay-0.2.12.yaml")
    latest_stable_manifest = index.with_name("replay-0.2.11.yaml")
    previous_stable_manifest = index.with_name("replay-0.2.10.yaml")
    a12_archive_manifest = index.with_name("replay-0.2.9.yaml")
    a11_archive_manifest = index.with_name("replay-0.2.8.yaml")
    a10_archive_manifest = index.with_name("replay-0.2.7.yaml")
    latest_archive_manifest = index.with_name("replay-0.2.6.yaml")
    previous_archive_manifest = index.with_name("replay-0.2.5.yaml")
    previous_manifest = index.with_name("replay-0.2.4.yaml")
    earlier_manifest = index.with_name("replay-0.2.3.yaml")
    old_manifest = index.with_name("replay-0.2.2.yaml")
    older_manifest = index.with_name("replay-0.2.1.yaml")
    first_managed_manifest = index.with_name("replay-0.2.0.yaml")
    legacy_manifest = index.with_name("replay-0.1.0.yaml")
    digest = hashlib.sha256(manifest.read_bytes()).hexdigest()
    previous_release_digest = hashlib.sha256(previous_release_manifest.read_bytes()).hexdigest()
    previous_candidate_digest = hashlib.sha256(previous_candidate_manifest.read_bytes()).hexdigest()
    current_manifest_archive_digest = hashlib.sha256(current_manifest_archive.read_bytes()).hexdigest()
    previous_current_digest = hashlib.sha256(previous_current_manifest.read_bytes()).hexdigest()
    current_archive_digest = hashlib.sha256(current_archive_manifest.read_bytes()).hexdigest()
    latest_stable_digest = hashlib.sha256(latest_stable_manifest.read_bytes()).hexdigest()
    previous_stable_digest = hashlib.sha256(previous_stable_manifest.read_bytes()).hexdigest()
    a12_archive_digest = hashlib.sha256(a12_archive_manifest.read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256(a11_archive_manifest.read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256(a10_archive_manifest.read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256(latest_archive_manifest.read_bytes()).hexdigest()
    previous_archive_digest = hashlib.sha256(previous_archive_manifest.read_bytes()).hexdigest()
    previous_digest = hashlib.sha256(previous_manifest.read_bytes()).hexdigest()
    earlier_digest = hashlib.sha256(earlier_manifest.read_bytes()).hexdigest()
    old_digest = hashlib.sha256(old_manifest.read_bytes()).hexdigest()
    older_digest = hashlib.sha256(older_manifest.read_bytes()).hexdigest()
    first_managed_digest = hashlib.sha256(first_managed_manifest.read_bytes()).hexdigest()
    legacy_digest = hashlib.sha256(legacy_manifest.read_bytes()).hexdigest()
    assert digest == "fe523fa02e66ae7033461e17e702b15932e27b8e98f1bf631326a02e5707c1b4"
    assert previous_release_digest == "86426858cb95369b82e6e5018319343a162bef7c3bf4fa5f365b566fd06f13a5"
    assert previous_candidate_digest == "ede4e24ca3028a97ede16804db134f7b2cd7e2af88a38f3207d576cd25e5c9eb"
    assert current_manifest_archive_digest == "ac3f70dedbdf0a270bb5347edb3fed3c6fef60e2c2f4618fdfe658164dffde3d"
    assert previous_current_digest == "f38f3ed849197ed58d9e478743524cc9aec4a05957215cf90dd30700299aa316"
    assert current_archive_digest == "67b09b1baa7dc7b4a97bb3631df31307320c2d7780470ad17cae6b9b09081712"
    assert latest_stable_digest == "bd0f5f2a1b0b3f9ff478e4bc3642e89c4abd509ea83fc9aea28721cff504e438"
    assert previous_stable_digest == "24d241a7e7e7c3c3d39ca8eea82cd38d1e15b20df3f0f71d1053ebb8e29f4370"
    assert a12_archive_digest == "d9c6095723fdcc1ecfcbad53dbfd1e427d72538860bd465ff063307ddab4178f"
    assert a11_archive_digest == "c69910ac7a9ff342d82535b8252f9d9b1e05a1106969fc1d4f98443460de4bff"
    assert a10_archive_digest == "96c95c745caecbade92214a012dddf42bfaa0730ae6fa54dcf154c52fb2b3082"
    assert latest_archive_digest == "8fa2637d7755fc20e63c63c866760740f185d0552042f755f3b17695d93b69ca"
    assert previous_archive_digest == "44500d36cbd847d34ff0391ce272495d6bdcce888d6133260127c93747113187"
    assert previous_digest == "ba28621262b521657408bb33eb7efc45ac8af1ca332a66f5168e6251f7332723"
    assert earlier_digest == "1320f02a7d471af5952137aad7f4a5781abc4d6f27aab3c92f27eca615969622"
    assert old_digest == "667f627a7672fe165315a9752b7f9c7d0d5c68c82badac591770022fd3d848fc"
    assert older_digest == "1a3706471d5a6f00372dc5326b455cee18798c3e5f4f1329d51395d7d0f4f120"
    assert first_managed_digest == "0a483eb765ce6d09c88f929a46a31266bca373e0d076f42cc91bee1e2dd01698"
    assert legacy_digest == "327eda9b41a4f49a35ef7e6e23b39f2fffa39ab95919aa938ea19d4fd24e2cf8"
    index_text = index.read_text(encoding="utf-8")
    manifest_text = manifest.read_text(encoding="utf-8")
    assert digest in index_text
    assert previous_release_digest in index_text
    assert previous_candidate_digest in index_text
    assert current_manifest_archive_digest in index_text
    assert previous_current_digest in index_text
    assert current_archive_digest in index_text
    assert latest_stable_digest in index_text
    assert previous_stable_digest in index_text
    assert a12_archive_digest in index_text
    assert a11_archive_digest in index_text
    assert a10_archive_digest in index_text
    assert latest_archive_digest in index_text
    assert previous_archive_digest in index_text
    assert previous_digest in index_text
    assert earlier_digest in index_text
    assert old_digest in index_text
    assert older_digest in index_text
    assert first_managed_digest in index_text
    assert legacy_digest in index_text
    assert "stable: 0.2.30" in index_text
    assert "replay-0.1.0.yaml" in index_text
    assert "replay-0.2.0.yaml" in index_text
    assert "replay-0.2.1.yaml" in index_text
    assert "replay-0.2.2.yaml" in index_text
    assert "replay-0.2.3.yaml" in index_text
    assert "replay-0.2.4.yaml" in index_text
    assert "replay-0.2.5.yaml" in index_text
    assert "replay-0.2.6.yaml" in index_text
    assert "replay-0.2.7.yaml" in index_text
    assert "replay-0.2.8.yaml" in index_text
    assert "replay-0.2.9.yaml" in index_text
    assert "replay-0.2.10.yaml" in index_text
    assert "replay-0.2.11.yaml" in index_text
    assert "replay-0.2.12.yaml" in index_text
    assert "replay-0.2.13.yaml" in index_text
    assert "replay-0.2.14.yaml" in index_text
    assert "replay-0.2.15.yaml" in index_text
    assert "replay-0.2.16.yaml" in index_text
    assert "replay-0.2.25.yaml" in index_text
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
    assert "service: fluid.replay" in manifest_text
    assert "service: render.state.apply" in manifest_text
    assert "equals: render" in manifest_text

    parsed = load_config_file(manifest)
    component = ComponentManifest.from_mapping(
        parsed.data,
        source=manifest.resolve().as_uri(),
        provider="fastsim-plugin-replay",
    )
    services = component.semantics["plugin"]["services"]
    assert {item["service"] for item in services["required"] if not isinstance(item, str)} == {
        "control",
        "control.targets",
        "render.state.apply",
    }


def test_factory_descriptor_is_the_exact_core_spi_value() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/replay"
    assert descriptor.plugin_version == "0.2.30"
    assert descriptor.api_version == "fastsim-plugin-runtime/1"


def test_complete_config_schema_uses_core_compiler_dialect() -> None:
    from fastsim.config.compiler import _validate_config_schema

    manifest = load_config_file(component_index().with_name("replay.yaml")).data
    config = dict(manifest["defaults"])
    config["source"] = {"uri": "artifact://recording", "sha256": "a" * 64}
    config["render"] = dict(config["render"], component_overrides=[
        {"source_sha256": "b" * 64, "target_sha256": "c" * 64}])
    diagnostics = []
    _validate_config_schema(config, manifest["config_schema"], "replay.config", diagnostics,
                            component="plugin://fastsim/replay")
    assert diagnostics == []
