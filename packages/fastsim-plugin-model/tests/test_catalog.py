from __future__ import annotations

import hashlib
from pathlib import Path

from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompiler
from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plan import thaw
from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_model.catalog import component_index
from fastsim_plugin_model.factory import plugin_factory


def _register_test_config_component(
    registry: ComponentRegistry,
    *,
    identity: str,
    api_version: str,
    entry_point_group: str,
) -> None:
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": identity,
            "version": "1.0.0",
            "kind": "config_component",
            "capabilities": [],
            "requires": [],
            "defaults": {},
            "semantics": {
                "config_component": {
                    "schema": "fastsim-config-component/1",
                    "api_version": api_version,
                    "capability_digest": f"sha256:{'0' * 64}",
                    "runtime": {
                        "distribution": "fastsim-test-component",
                        "distribution_version": "1.0.0",
                        "entry_point_group": entry_point_group,
                        "entry_point_name": identity,
                        "entry_point_value": "fastsim_test_component:create_factory",
                    },
                }
            },
            "config_schema": {},
            "variants": {"*": {}},
        },
        stable=True,
        source=f"test://{identity}",
        provider="test",
    )


def test_catalog_preserves_released_hosts_and_publishes_compatible_host() -> None:
    index = component_index()
    shell_manifest = index.with_name("model-0.1.0.yaml")
    earlier_host_manifest = index.with_name("model-0.2.0.yaml")
    previous_host_manifest = index.with_name("model-0.2.1.yaml")
    prior_archive_manifest = index.with_name("model-0.2.2.yaml")
    latest_archive_manifest = index.with_name("model-0.2.3.yaml")
    a10_archive_manifest = index.with_name("model-0.2.4.yaml")
    a11_archive_manifest = index.with_name("model-0.2.5.yaml")
    a12_archive_manifest = index.with_name("model-0.2.6.yaml")
    a15_archive_manifest = index.with_name("model-0.2.7.yaml")
    host_manifest = index.with_name("model.yaml")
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
    assert shell_digest == "c63a995bc3a1073a85a9ad12d7b851e27b8da13db5bfe576f2568661686369c3"
    assert earlier_host_digest == "ec7f63fb2577cff46427e3bd9cc16bfca3facce04d84f4b32de0472dbc5c5b98"
    assert previous_host_digest == "86b30212f22aecd20097465a9a83eb327a8983387960277220d6951d67aec793"
    assert prior_archive_digest == "2d7f0a6d0d3c5f5b33d5c3e796abbf78bbe800588cfbf81bd7f42e0d1a00fe2b"
    assert latest_archive_digest == "bfa78679713c89d1478f2bbe8c33d1934a67cef5cccce6a13187ddca209c915a"
    assert a10_archive_digest == "7112b1d4fe9e1d3739cf0ec7c2415ae3598be1d4bfb235d5d6bad3314f759848"
    assert a11_archive_digest == "908b0082c4b8541cf7898a7bf3f9175a9f2e608334a67aea70312a42c379f01a"
    assert a12_archive_digest == "b1a1c1bcfd429e02a5ec3449e2659f8540bd4bf21eb5a9ee5d1f653b06bb41d7"
    assert a15_archive_digest == "753192bf69cb23e2acbb979b1b1970433f9ad0107f7e7ff78775f9d439016e5d"
    archived_host_digest = hashlib.sha256(index.with_name("model-0.2.9.yaml").read_bytes()).hexdigest()
    assert archived_host_digest == "c00ba56212fced0b6377bb45c452bd51251912dff7dcc178bfc87be489c7f5a3"
    assert hashlib.sha256(index.with_name("model-0.2.8.yaml").read_bytes()).hexdigest() == (
        "3c6f335a1165a660cd27c50b4de39a40b6e66d2465f9877d1998b591f3f18f4f"
    )
    text = index.read_text(encoding="utf-8")
    assert "stable: 0.2.10" in text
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
            archived_host_digest,
            host_digest,
        )
    )


def test_factory_and_manifest_publish_the_same_compatible_host_release() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/model"
    assert descriptor.plugin_version == "0.2.10"
    path = component_index().with_name("model.yaml").resolve()
    parsed = load_config_file(path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=path.as_uri(),
        provider="fastsim-plugin-model",
    )
    assert manifest.identity == "plugin://fastsim/model"
    assert str(manifest.version) == "0.2.10"


def test_current_manifest_compiles_with_the_real_core_config_compiler(tmp_path: Path) -> None:
    """Keep the published schema inside the exact Core compiler dialect."""

    registry = ComponentRegistry()
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://test/arm",
            "version": "1.0.0",
            "kind": "robot",
            "capabilities": ["articulation"],
            "requires": [],
            "defaults": {},
            "semantics": {
                "groups": {"arm": ["joint_1"]},
                "joint_units": {"joint_1": "rad"},
                "joints": ["joint_1"],
                "links": ["base_link", "tool0"],
            },
            "config_schema": {},
            "variants": {"*": {}},
        },
        stable=True,
        source="test://robot/arm",
        provider="test",
    )
    _register_test_config_component(
        registry,
        identity="model-adapter://test/joint",
        api_version="fastsim-model-adapter/1",
        entry_point_group="fastsim.model_adapters",
    )
    _register_test_config_component(
        registry,
        identity="model-transport://test/loopback",
        api_version="fastsim-model-transport/1",
        entry_point_group="fastsim.model_transports",
    )
    manifest_path = component_index().with_name("model.yaml").resolve()
    registry.register(
        load_config_file(manifest_path).data,
        stable=True,
        source=manifest_path.as_uri(),
        provider="fastsim-plugin-model",
    )
    compiler = ConfigCompiler(
        registry,
        ResourceResolver(trusted_roots=[tmp_path], cache_dir=tmp_path / "cache"),
    )

    compiled = compiler.compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "model-catalog-compiler-contract",
            "backend": "mujoco",
            "scenario": {"scene": {"robots": {"arm": {"use": "robot://test/arm"}}}},
            "plugins": {
                "model": {
                    "use": "plugin://fastsim/model",
                    "bindings": {"actor": "arm"},
                    "config": {
                        "policy": {"use": "model-adapter://test/joint", "config": {}},
                        "transport": {"use": "model-transport://test/loopback", "config": {}},
                        "observations": {
                            "mode": "explicit",
                            "channels": {"joint_position": "robot.joint_position"},
                        },
                    },
                }
            },
        }
    )

    effective = thaw(compiled.effective)
    scheduling = effective["plugins"]["model"]["config"]["scheduling"]
    assert scheduling["execution_timeout_s"] is None
    assert scheduling["trigger_after_applied_frames"] == 20
