from __future__ import annotations

import hashlib
from pathlib import Path

from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompiler
from fastsim.plugins import PluginBinding, run_plugin_conformance
from fastsim_plugin_example.factory import plugin_factory


def test_template_manifest_compiles_and_factory_conforms(tmp_path: Path) -> None:
    catalog = Path(__file__).parents[1] / "src" / "fastsim_plugin_example" / "catalog"
    manifest = catalog / "example.yaml"
    assert hashlib.sha256(manifest.read_bytes()).hexdigest() in (catalog / "index.yaml").read_text(encoding="utf-8")

    resolver = ResourceResolver(trusted_roots=[catalog, tmp_path], cache_dir=tmp_path / "cache", offline=True)
    registry = ComponentRegistry()
    registry.load_index(catalog / "index.yaml", resolver=resolver, provider="fastsim-plugin-example")
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://example/arm",
            "version": "1.0.0",
            "kind": "robot",
            "semantics": {"groups": {"arm": ["joint1"]}, "joints": ["joint1"]},
            "variants": {"*": {}},
        },
        stable=True,
    )
    plan = (
        ConfigCompiler(registry, resolver)
        .compile_mapping(
            {
                "schema": "fastsim/2",
                "name": "template-conformance",
                "backend": "pybullet",
                "scenario": {"scene": {"robots": {"arm": {"use": "robot://example/arm"}}}},
                "control": {"precedence": ["example"]},
                "plugins": {"example": {"use": "plugin://fastsim/example"}},
            }
        )
        .execution_plan
    )
    report = run_plugin_conformance(plugin_factory(), binding=PluginBinding.from_plan(plan, "example"))
    assert report.passed, report.to_json()
